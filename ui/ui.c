// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
/* AnalogAscention UI: states, keys, settings handling. Drawing is in ui_draw.c. */
#include "ui_internal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------------ menu map (MenuMap.dc.html, LATER rows left out) */

static const ui_row_t rows_channel[] = {
    { ROW_BAND,   UI_SET_BAND,         "Band",          "The band of the channel you watch; changing it keeps the channel number.", LV_BASIC },
    { ROW_CHAN,   UI_SET_CHANNEL,      "Channel",       "Channel 1 to 8 in the band; the picture follows as you step.", LV_BASIC },
    { ROW_FREQ,   UI_SET_FREQ_MHZ,     "Frequency",     "Any frequency in 1 MHz steps; while editing, LEFT and RIGHT jump 10 MHz.", LV_BASIC },
    { ROW_SET,    UI_SET_FINE_TUNE,    "Fine tune",     "AUTO follows a transmitter that is a little off its channel, or set -3 to +3 MHz by hand.", LV_ADV },
    { ROW_HEADER, 0,                   "SEARCH",        NULL, LV_BASIC },
    { ROW_ACTION, ACT_SEARCH,          "Auto search",   "Checks every channel and lists the ones that show a picture.", LV_BASIC },
    { ROW_SET,    UI_SET_SEARCH_BANDS, "Search bands",  "ALL checks 88 channels; COMMON checks only bands A, B, E, F, R and L.", LV_BASIC },
    { ROW_HEADER, 0,                   "VIDEO",         NULL, LV_BASIC },
    { ROW_SET,    UI_SET_STANDARD,     "Standard",      "AUTO detects NTSC or PAL from the camera; set it by hand if the picture rolls.", LV_BASIC },
};

static const ui_row_t rows_picture[] = {
    { ROW_SET,    UI_SET_BRIGHTNESS,      "Brightness",      "Lifts or lowers the picture; 0 is the camera's own. LEFT / RIGHT or a held key: 10 a step.", LV_BASIC },
    { ROW_SET,    UI_SET_CONTRAST,        "Contrast",        "Stretches or squeezes dark to light, and the colour with it; 100 % is the camera's own.", LV_BASIC },
    { ROW_SET,    UI_SET_SATURATION,      "Saturation",      "How strong the colours are: 100 % is what the camera sends, 0 % is black and white.", LV_BASIC },
    { ROW_SET,    UI_SET_HUE,             "Hue",             "Turns all colours, all the way round; 0 follows the colour burst.", LV_ADV },
    { ROW_SET,    UI_SET_GAMMA,           "Gamma",           "Above 1.00 lighter mid-tones, below darker; black and white stay where they are.", LV_ADV },
    { ROW_SET,    UI_SET_BLACK_LEVEL,     "Black level",     "The camera's black: AUTO is 7.5 IRE on NTSC, 0 on PAL. Lower it if shadows look crushed.", LV_ADV },
    { ROW_SET,    UI_SET_WHITE_LEVEL,     "White level",     "The level shown as white, 100 IRE by the standard. Higher if bright parts blow out.", LV_ADV },
    { ROW_SET,    UI_SET_HIGHLIGHTS,      "Highlights",      "Above white: ROLL OFF keeps detail in bright parts and OSD text, CUT AT 100 clips them.", LV_ADV },
    { ROW_SET,    UI_SET_COLOUR_TEMP,     "Colour temp",     "White balance: - warmer (amber), + cooler (blue).", LV_ADV },
    { ROW_SET,    UI_SET_TINT,            "Tint",            "White balance: - greener, + more magenta.", LV_ADV },
    { ROW_SET,    UI_SET_LEVEL_FIX,       "Level colour fix", "ON corrects the colour the radio loses and turns in bright parts (pale or pink walls).", LV_ADV },
    { ROW_SET,    UI_SET_SHARPNESS,       "Sharpness",       "Sharpens edges; PEAK 1 to 4 boost them further and show more noise.", LV_BASIC },
    { ROW_SET,    UI_SET_DMA_DETAIL,      "DMA detail",      "DMA only. FINE: less dot crawl on colour edges. CRISP: sharper as well (FINE when the signal is weak).", LV_ADV },
    { ROW_SET,    UI_SET_NOISE_REDUCTION, "Noise reduction", "Smooths the grain of a weak picture at the cost of some detail.", LV_ADV },
    { ROW_SET,    UI_SET_COLOUR,          "Colour",          "OFF shows black and white, which can look cleaner on a weak signal.", LV_ADV },
    { ROW_HEADER, 0,                      "SCREEN",          NULL, LV_BASIC },
    { ROW_SET,    UI_SET_ASPECT,          "Aspect",          NULL /* per value, see aspect_help */, LV_BASIC },
    { ROW_SET,    UI_SET_MIRROR,          "Mirror",          "Swaps left and right, for a camera that is mounted mirrored.", LV_BASIC },
    { ROW_SET,    UI_SET_FLIP,            "Flip",            "Turns the picture upside down.", LV_BASIC },
    { ROW_SET,    UI_SET_NEGATIVE,        "Negative",        "Swaps light and dark.", LV_ADV },
    { ROW_SET,    UI_SET_FIELD_DISPLAY,   "Field display",   "STEADY keeps picture and OSD still. STEADY OSD / STEADY PICTURE show one field at a time.", LV_ADV },
    { ROW_HEADER, 0,                      "PRESETS",         NULL, LV_BASIC },
    { ROW_SET,    UI_SET_PIC_SLOT,        "Preset slot",     "Which of the three presets Save and Load use.", LV_ADV },
    { ROW_ACTION, ACT_SLOT_SAVE,          "Save to slot",    "Keeps brightness ... colour above in the chosen slot, for this camera or this light.", LV_ADV },
    { ROW_ACTION, ACT_SLOT_LOAD,          "Load slot",       "Sets brightness ... colour above from the chosen slot.", LV_ADV },
    { ROW_ACTION, ACT_GOGGLE,             "Goggle look",     "Sets the rows above to a goggle-like look: colour fix on, richer colour, crisper.", LV_BASIC },
    { ROW_ACTION, ACT_RESET,              "Reset picture",   "Puts every setting on this tab back to its starting value; the slots stay.", LV_BASIC },
};

static const ui_row_t rows_signal[] = {
    { ROW_SET,    UI_SET_ANTENNA,   "Antenna",        "AUTO uses the stronger antenna; A or B keeps one fixed.", LV_ADV },
    { ROW_SET,    UI_SET_GAIN,      "Gain",           "AUTO sets the receiver gain itself; a fixed level can help very close to the transmitter.", LV_ADV },
    { ROW_HEADER, 0,                "ON SCREEN",      NULL, LV_BASIC },
    { ROW_SET,    UI_SET_BANNER,    "Banner",         "When the channel banner shows: never, for 4 seconds after a change, or all the time.", LV_BASIC },
    { ROW_SET,    UI_SET_READOUT,   "Signal readout", "How the banner shows the signal: bars, a dB number, or both.", LV_BASIC },
    { ROW_SET,    UI_SET_NO_SIGNAL, "Without signal", "What the screen shows when the picture is lost; NO SIGNAL always shows.", LV_BASIC },
    { ROW_HEADER, HDR_OUTPUT,       "OUTPUT",         NULL, LV_BASIC },
    { ROW_SET,    UI_SET_DISPLAY,   "Display",        "TEAR-FREE shows whole frames; LOW DELAY shows rows as they come; LOWEST DELAY may tear.", LV_BASIC },
    { ROW_RES,    UI_SET_OUT_W,     "Resolution",     "The screen's resolution; AUTO: the screen's best. A new mode is undone after 10 s unless you press OK.", LV_BASIC },
    { ROW_RATE,   UI_SET_OUT_MILLIHZ, "Refresh rate", "Frames per second sent to the screen; AUTO: the least delay the screen takes. Undone after 10 s without OK.", LV_BASIC },
    { ROW_ACTION, ACT_HDMI_TEST,    "HDMI test",      "Tries the modes that suit this screen, best first, 10 s each. Press OK on one you can see to keep it.", LV_ADV },
    { ROW_SET,    UI_SET_VSYNC_LOCK, "Refresh Sync",  "Screen in step with the camera: less delay. AUTO: where the screen takes it. OFF if it flickers or goes dark.", LV_ADV },
    { ROW_ACTION, ACT_DETAILS,      "Signal details", "Shows the signal level, the lock, how much each antenna is used, and the drops.", LV_BASIC },
    { ROW_HEADER, 0,                "RECEPTION",      NULL, LV_BASIC },
    { ROW_SET,    UI_SET_DIVERSITY, "Diversity",      "How AUTO picks the antenna. FRAME as before, LAST-LINE PROBE decides later, PER LINE every line.", LV_ADV },
    { ROW_SET,    UI_SET_FUSION,    "Antennas",       "SELECT: the better antenna. FUSION: both decoded together (experimental, more CPU). Restarts, ~30 s.", LV_ADV },
    { ROW_SET,    UI_SET_WEAK_ASSIST, "Weak signal assist", "AUTO smooths noise and sparkles on a weak signal; a strong picture is unchanged.", LV_ADV },
    { ROW_SET,    UI_SET_NARROW,    "Narrow filter",  "AUTO narrows the receive filter while the wide one fails and goes back for colour at once; ALWAYS keeps it.", LV_ADV },
    { ROW_SET,    UI_SET_FADE_HOLD, "Fade hold",      "Keeps the last picture through a short fade instead of noise or static.", LV_ADV },
    { ROW_SET,    UI_SET_AUDIO,     "Audio",          "DMA only. The transmitter's microphone over HDMI: most send it on 6.5 MHz, some on 6.0.", LV_ADV },
    { ROW_SET,    UI_SET_SAMPLE_PATH, "Sample path",  "DMA (default) reads every sample, antenna diversity per line; STANDARD is the fallback. Restarts, ~30 s.", LV_ADV },
};

static const ui_row_t rows_dvr[] = {
    { ROW_ACTION, ACT_RECORD,            "Record",              "Starts or stops recording, the same as the REC key.", LV_BASIC },
    { ROW_ACTION, ACT_RECORDINGS,        "Recordings",          "Plays or deletes the recordings on the memory card.", LV_BASIC },
    { ROW_SET,    UI_SET_DVR_QUALITY,    "Quality",             "A higher bit rate looks better and fills the card faster.", LV_BASIC },
    { ROW_INFO,   INFO_FORMAT,           "Format",              "Recordings are H.264 video in MP4 files.", LV_ADV },
    { ROW_SET,    UI_SET_DVR_ON_LOSS,    "When signal is lost", "KEEP goes on recording the static; PAUSE waits until the picture comes back.", LV_BASIC },
    { ROW_INFO,   INFO_SPACE,            "Space left",          "Free space on the memory card.", LV_BASIC },
    { ROW_SET,    UI_SET_RXLOG,          "Reception log",       "Writes a small signal log (.csv) next to each recording, or always, for test reports.", LV_ADV },
    { ROW_SET,    UI_SET_REC_MARK,       "Recording mark",      "ON shows REC and the time in a corner of the picture while recording; OFF keeps it clean.", LV_BASIC },
};

static const ui_row_t rows_system[] = {
    { ROW_ACTION, ACT_BACK_HD,      "Back to HD",   "Restarts the radio in HD digital mode; press OK twice.", LV_BASIC },
    { ROW_SET,    UI_SET_STARTUP,   "Start-up",     "What the box starts in after power-on: ALWAYS HD is its normal HD mode, REMEMBER the mode in use last.", LV_BASIC },
    { ROW_SET,    UI_SET_LOOK,      "Look",         "The colour theme; this version has the fpvOS look only.", LV_ADV },
    { ROW_SET,    UI_SET_MENU_SIDE, "Menu side",    "Puts the menu and the channel panel on the left or the right edge.", LV_BASIC },
    { ROW_SET,    UI_SET_DEBUG_LOG, "Debug log",    "Writes a log file for reporting problems.", LV_ADV },
    { ROW_SET,    UI_SET_USB_VIDEO, "USB video",    "ON sends the picture as a webcam over the USB-C port, for a phone or PC. The USB link drops for a second.", LV_ADV },
    { ROW_ACTION, ACT_DIAG,         "Diagnostic capture", "Saves 1 s of the raw radio signal and the receiver's state to the card as one .zip, for a bug report.", LV_ADV },
    { ROW_SET,    UI_SET_ADVANCED,  "Advanced settings", "ON shows every row: radio, decoder and picture fine-tuning, test tools. OFF: the everyday rows only.", LV_BASIC },
    { ROW_HEADER, 0,                "INFO",         NULL, LV_BASIC },
    { ROW_INFO,   INFO_ABOUT,       "About",        "AnalogAscention, an analog 5.8 GHz receiver. Free software, GPL-3.0.", LV_BASIC },
    { ROW_INFO,   INFO_IMAGE,       "Radio image",  "The radio firmware in use; it is loaded into memory only, nothing is flashed.", LV_ADV },
    { ROW_INFO,   INFO_TEMP,        "Temperature",  "Temperature inside the box; with a radio that reports it, the radio's own too.", LV_BASIC },
    { ROW_INFO,   INFO_SCREEN,      "Screen",       "The screen's name as it reports it (EDID), the display mode in use and why.", LV_ADV },
};

#define TAB(name, r) { name, r, (int)(sizeof r / sizeof r[0]) }
const ui_tab_t ui_tabs[UI_NTABS] = {
    TAB("CHANNEL", rows_channel), TAB("PICTURE", rows_picture), TAB("SIGNAL", rows_signal),
    TAB("DVR", rows_dvr), TAB("SYSTEM", rows_system),
};

int ui_row_selectable(const ui_row_t *r) { return r->kind != ROW_HEADER; }

/* the basic menu: the receiver turned the Advanced settings row on (ui_set_advanced_toggle) and the row says OFF */
int ui_menu_basic(const ui_t *ui) { return ui->adv_toggle && !ui->val[UI_SET_ADVANCED]; }

void ui_set_advanced_toggle(ui_t *ui, int on)
{
    ui->adv_toggle = on != 0;
    ui->dirty = 1;
}

int ui_rows_any(const ui_t *ui, const ui_row_t *rows, int n)
{
    for (int i = 0; i < n; i++)
        if (ui_row_selectable(&rows[i]) && ui_row_visible(ui, &rows[i])) return 1;
    return 0;
}

int ui_tab_visible(const ui_t *ui, int tab)
{
    if (tab < 0 || tab >= UI_NTABS) return 0;
    return !ui_menu_basic(ui) || ui_rows_any(ui, ui_tabs[tab].rows, ui_tabs[tab].nrows);
}

/* basic menu: a header shows only with a row under it (up to the next header or the tab's end). Headers outside
   ui_tabs (none today) show. */
static int header_has_rows(const ui_t *ui, const ui_row_t *h)
{
    for (int t = 0; t < UI_NTABS; t++) {
        const ui_tab_t *tab = &ui_tabs[t];
        if (h < tab->rows || h >= tab->rows + tab->nrows) continue;
        int i = (int)(h - tab->rows) + 1, j = i;
        while (j < tab->nrows && tab->rows[j].kind != ROW_HEADER) j++;
        return ui_rows_any(ui, tab->rows + i, j - i);
    }
    return 1;
}

int ui_row_visible(const ui_t *ui, const ui_row_t *r)
{
    if (r->kind == ROW_SET && r->id == UI_SET_ADVANCED) return ui->adv_toggle;
    if (ui_menu_basic(ui)) {                              /* (the rows' own conditions below still apply) */
        if (r->level == LV_ADV) return 0;
        if (r->kind == ROW_HEADER && !header_has_rows(ui, r)) return 0;
    }
    if (r->kind == ROW_ACTION && r->id == ACT_RECORDINGS) return ui->ops.rec_count && ui->ops.rec_info;
    if (r->kind == ROW_SET && r->id == UI_SET_ANTENNA) return ui->st.can_force_antenna;  /* needs radio support */
    if (r->kind == ROW_SET && r->id == UI_SET_DIVERSITY) return ui->st.can_diversity;
    if (r->kind == ROW_SET && r->id == UI_SET_FUSION) return ui->st.can_fusion;     /* the DMA path, the pair stream built in, its radio image there */
    if (r->kind == ROW_SET && r->id == UI_SET_VSYNC_LOCK) return ui->st.can_vsync_lock;
    if (r->kind == ROW_SET && r->id == UI_SET_HUE)
        return !(ui->st.pal && ui->st.locked);          /* PAL: no hue (phase errors cancel) */
    /* (Level colour fix: shown with PAL too - the fast decoder's fix is PAL's and NTSC's and ON by default, so it must
        be reachable to turn it off on a PAL picture) */
    if (r->kind == ROW_ACTION && r->id == ACT_DIAG) return ui->st.can_diag;
    if (r->kind == ROW_ACTION && r->id == ACT_HDMI_TEST) return ui->ops.out_modes && ui->ops.out_apply && ui->ops.out_candidates;
    if (r->kind == ROW_INFO && r->id == INFO_SCREEN) return ui->st.screen_name != NULL;
    if (r->kind == ROW_SET && (r->id == UI_SET_DMA_DETAIL || r->id == UI_SET_AUDIO)) return ui->val[UI_SET_SAMPLE_PATH] == 1;   /* DMA wide only */
    if (r->kind == ROW_RES || r->kind == ROW_RATE || (r->kind == ROW_HEADER && r->id == HDR_OUTPUT))
        return ui->ops.out_modes && ui->ops.out_apply;
    return 1;
}

/* When the menu opens, no tab may keep its cursor on a row where a single OK changes the picture
 * or the channel: Auto search (switches to the search screen) and Reset picture. Those go back to
 * the first row of their tab. Every other row needs at least two keys (OK to edit, then an arrow;
 * Back to HD asks again) before anything changes. */
static void menu_safe_rows(ui_t *ui)
{
    for (int t = 0; t < UI_NTABS; t++) {
        const ui_row_t *r = &ui_tabs[t].rows[ui->sel[t]];
        if (r->kind == ROW_ACTION && (r->id == ACT_SEARCH || r->id == ACT_RESET || r->id == ACT_SLOT_SAVE || r->id == ACT_SLOT_LOAD ||
                                      r->id == ACT_GOGGLE || r->id == ACT_HDMI_TEST)) ui->sel[t] = 0;
    }
}

/* keep the menu cursor off rows that are hidden (on opening, changing tab, or when a row goes away) */
static void menu_fix_sel(ui_t *ui)
{
    if (!ui_tab_visible(ui, ui->tab)) {                  /* (basic menu: a tab with no row left; SYSTEM always has one) */
        for (int n = 1; n < UI_NTABS; n++)
            if (ui_tab_visible(ui, (ui->tab + n) % UI_NTABS)) { ui->tab = (ui->tab + n) % UI_NTABS; break; }
        ui->editing = 0;
    }
    const ui_tab_t *t = &ui_tabs[ui->tab];
    int i = ui->sel[ui->tab];
    if (ui_row_selectable(&t->rows[i]) && ui_row_visible(ui, &t->rows[i])) return;
    ui->editing = 0;
    for (int n = 0; n < t->nrows; n++) {
        i = (i + 1) % t->nrows;
        if (ui_row_selectable(&t->rows[i]) && ui_row_visible(ui, &t->rows[i])) break;
    }
    ui->sel[ui->tab] = i;
}

/* ------------------------------------------------------------------ helpers */

static void mark_change(ui_t *ui)
{
    ui->save_pending = 1;
    ui->change_ms = ui->now;
}

static void set_value(ui_t *ui, int id, int v)
{
    if (ui->val[id] == v) return;
    ui->val[id] = v;
    mark_change(ui);
    if (ui->ops.setting) ui->ops.setting(ui->user, id, v);
}

/* The frequency shown: the receiver's, except that a report within the fine tune range (+-3 MHz)
 * of the frequency the UI asked for shows the asked one (so AUTO fine tune does not make the
 * shown channel wander or the banner pop up). */
int ui_cur_khz(const ui_t *ui)
{
    int set = ui->val[UI_SET_FREQ_MHZ] * 1000;
    if (ui->have_st && ui->st.khz > 0 && abs(ui->st.khz - set) > 3500) return ui->st.khz;
    return set;
}

int ui_cur_channel(const ui_t *ui, int khz, int *band, int *ch)
{
    int pb = ui->val[UI_SET_BAND], pc = ui->val[UI_SET_CHANNEL];
    int mhz = (khz + 500) / 1000;
    if (ui_channel_khz(pb, pc) == mhz * 1000) {
        *band = pb;
        *ch = pc;
        return 1;
    }
    return ui_channel_find(khz, band, ch);
}

void ui_chan_id(const ui_t *ui, int khz, char *buf, int n)
{
    int b, c;
    if (ui_cur_channel(ui, khz, &b, &c)) snprintf(buf, (size_t)n, "%c%d", ui_band_letter(b), c + 1);
    else snprintf(buf, (size_t)n, "%d", (khz + 500) / 1000);
}

static void banner_show(ui_t *ui, int forced)
{
    if (!forced && ui->val[UI_SET_BANNER] == 0) return;
    ui->banner_on = 1;
    ui->banner_until = ui->now + BANNER_MS;
}

/* Tune to mhz; band/ch say which table cell was picked (-1 = none). */
static void tune(ui_t *ui, int mhz, int band, int ch)
{
    if (mhz < UI_FREQ_MIN_MHZ) mhz = UI_FREQ_MIN_MHZ;
    if (mhz > UI_FREQ_MAX_MHZ) mhz = UI_FREQ_MAX_MHZ;
    if (band < 0 && !ui_channel_find(mhz * 1000, &band, &ch)) {
        band = ui->val[UI_SET_BAND];
        ch = ui->val[UI_SET_CHANNEL];
    }
    if (ui->val[UI_SET_FREQ_MHZ] != mhz || ui->val[UI_SET_BAND] != band || ui->val[UI_SET_CHANNEL] != ch) {
        ui->val[UI_SET_FREQ_MHZ] = mhz;
        ui->val[UI_SET_BAND] = band;
        ui->val[UI_SET_CHANNEL] = ch;
        mark_change(ui);
    }
    if (ui->ops.tune) ui->ops.tune(ui->user, mhz * 1000);
    ui->st.khz = mhz * 1000;      /* shown at once; the next ui_tick confirms it */
    ui->prev_khz = ui->st.khz;
    banner_show(ui, 0);
}

static void tune_khz(ui_t *ui, int khz)
{
    int b, c;
    if (ui_channel_find(khz, &b, &c)) tune(ui, (khz + 500) / 1000, b, c);
    else tune(ui, (khz + 500) / 1000, -1, -1);
}

/* nearest table channel to khz (for the Band/Channel rows when off the table) */
static void nearest_channel(int khz, int *band, int *ch)
{
    int best = 1 << 30;
    *band = 0;
    *ch = 0;
    for (int b = 0; b < UI_BANDS; b++)
        for (int c = 0; c < 8; c++) {
            int d = abs(ui_channel_khz(b, c) - khz);
            if (d < best) { best = d; *band = b; *ch = c; }
        }
}

static void action(ui_t *ui, int id)
{
    if (ui->ops.action) ui->ops.action(ui->user, id);
}

/* starting or stopping a recording always shows the banner, whatever the Banner setting says */
static void rec_toggle(ui_t *ui)
{
    action(ui, UI_ACT_RECORD_TOGGLE);
    banner_show(ui, 1);
}

static int first_selectable(int tab);

/* ------------------------------------------------------------------ public: setup */

ui_t *ui_new(const ui_ops_t *ops, void *user, const char *settings_path)
{
    ui_t *ui = calloc(1, sizeof *ui);
    if (!ui) return NULL;
    if (ops) ui->ops = *ops;
    ui->user = user;
    if (settings_path) {
        ui->path = malloc(strlen(settings_path) + 1);
        if (ui->path) strcpy(ui->path, settings_path);
    }
    ui->osd = osd_new();
    if (!ui->osd) {
        free(ui->path);
        free(ui);
        return NULL;
    }
    ui_set_theme(ui, NULL);
    set_defaults(ui->val);
    for (int n = 0; n < UI_SLOTS; n++) set_defaults(ui->slots.val[n]);
    set_load(ui->path, ui->val, &ui->slots);
    for (int t = 0; t < UI_NTABS; t++) ui->sel[t] = first_selectable(t);
    ui->state = ST_START;
    ui->rec_n = -1;
    ui->st.khz = ui->val[UI_SET_FREQ_MHZ] * 1000;
    ui->prev_khz = ui->st.khz;
    ui->st.locked = 1;
    ui->was_locked = 1;
    for (int i = 0; i < UI_SET_COUNT; i++)
        if (ui->ops.setting && ui_setdesc[i].key && i != UI_SET_FREQ_MHZ && i != UI_SET_BAND && i != UI_SET_CHANNEL &&
            i != UI_SET_OUT_W && i != UI_SET_OUT_H && i != UI_SET_OUT_MILLIHZ)       /* the mode goes through out_apply */
            ui->ops.setting(ui->user, i, ui->val[i]);
    if (ui->ops.tune) ui->ops.tune(ui->user, ui->val[UI_SET_FREQ_MHZ] * 1000);
    ui->dirty = 1;
    return ui;
}

void ui_free(ui_t *ui)
{
    if (!ui) return;
    if (ui->save_pending) set_save(ui->path, ui->val, &ui->slots);
    osd_free(ui->osd);
    free(ui->recs);
    free(ui->path);
    free(ui);
}

int ui_save_now(ui_t *ui)
{
    if (!ui->save_pending) return 0;
    if (!ui->path) {
        ui->save_pending = 0;
        return 0;
    }
    int r = set_save(ui->path, ui->val, &ui->slots);
    if (r == 0) ui->save_pending = 0;
    return r;
}

/* ESC held for 10 s (the application times it): the output a screen cannot refuse. A screen that shows nothing on the
 * stored mode, rate or Refresh Sync leaves no menu to change them in, so this needs no picture: hold the key, count to
 * ten. The modes are tried in this order; out_apply refuses the ones the screen does not list. */
static void clock_now(ui_t *ui, unsigned now);
static int out_apply(ui_t *ui, int w, int h, int mhz);
void ui_safe_output(ui_t *ui, unsigned now_ms)
{
    static const ui_out_mode_t safe[] = {{1280, 720, 60000}, {1280, 720, 59940}, {1280, 720, 50000}, {720, 480, 59940},
                                         {640, 480, 60000}, {640, 480, 59940}, {0, 0, 0}};
    clock_now(ui, now_ms);
    ui->oc_active = 0;
    ui->ht_active = 0;
    ui->editing = 0;
    if (ui->state == ST_MENU || ui->state == ST_CHANNELS || ui->state == ST_START) ui->state = ST_LIVE;
    set_value(ui, UI_SET_VSYNC_LOCK, 0);
    set_value(ui, UI_SET_DISPLAY, 0);
    for (unsigned i = 0; i < sizeof safe / sizeof safe[0]; i++) {
        if (ui->ops.out_apply && out_apply(ui, safe[i].w, safe[i].h, safe[i].millihz) != 0) continue;
        ui->val[UI_SET_OUT_W] = safe[i].w;
        ui->val[UI_SET_OUT_H] = safe[i].h;
        ui->val[UI_SET_OUT_MILLIHZ] = safe[i].millihz;
        break;
    }
    mark_change(ui);
    ui->save_pending = 1;
    ui_save_now(ui);
    if (ui->state == ST_LIVE) banner_show(ui, 1);
    ui->dirty = 1;
}

int ui_get(const ui_t *ui, int id)
{
    if (id < 0 || id >= UI_SET_COUNT) return 0;
    if (id == UI_SET_BAND || id == UI_SET_CHANNEL) {
        int b, c;
        if (!ui_cur_channel(ui, ui->val[UI_SET_FREQ_MHZ] * 1000, &b, &c)) return -1;
        return id == UI_SET_BAND ? b : c;
    }
    return ui->val[id];
}

int ui_screen(const ui_t *ui) { return ui->state; }
void ui_invalidate(ui_t *ui) { ui->dirty = 1; }
int ui_picture_visible(const ui_t *ui) { return ui->state != ST_START && ui->state != ST_SEARCH; }
/* what the last ui_draw drew is nothing at all (the live view without a banner, a no-signal note or the REC mark; the
 * player with its bar hidden): the application may take the menu plane off and save the display its scan-out */
int ui_overlay_empty(const ui_t *ui)
{
    const ui_view_t *v = &ui->v;
    if (v->state == ST_LIVE) return !v->nosig && !v->banner && !v->rec_mark && !v->heat;
    if (v->state == ST_PLAYER) return !v->pl_bar;
    return 0;
}

static void clock_now(ui_t *ui, unsigned now)
{
    ui->now = now;
    if (!ui->clock_ok) {
        ui->clock_ok = 1;
        ui->start_ms = now;
        ui->last_tick = now;
        ui->lost_since = now;
        ui->lock_since = now;
    }
}

/* ------------------------------------------------------------------ channel panel */

/* reset (opened from live view): the cursor starts on the FREQUENCY button below the grid, where
 * neither OK (it only opens the frequency editor) nor an arrow changes the channel or the picture.
 * The tuned cell keeps its own marking in the grid, and the first UP enters the grid on it.
 * Coming back from the menu (reset 0) the cursor stays on the MENU button. */
static void panel_open(ui_t *ui, int reset)
{
    int b, c;
    ui->state = ST_CHANNELS;
    ui->freq_edit = 0;
    if (!reset) return;
    ui->pc_row = 11;
    ui->pc_btn = 1;              /* FREQUENCY */
    ui->pc_fresh = 1;
    if (!ui_cur_channel(ui, ui_cur_khz(ui), &b, &c)) nearest_channel(ui_cur_khz(ui), &b, &c);
    ui->pc_col = c;
}

static void search_start(ui_t *ui)
{
    ui->s_old_khz = ui_cur_khz(ui);
    ui->state = ST_SEARCH;
    ui->s_phase = SP_RUNNING;
    ui->s_saw = 0;
    ui->s_sel = 0;
    ui->s_sel_khz = 0;
    memset(ui->levels, 0, sizeof ui->levels);
    action(ui, UI_ACT_SEARCH_START);
}

static void key_channels(ui_t *ui, ui_key_t key)
{
    if (ui->freq_edit) {
        int m = ui->freq_edit_mhz;
        switch (key) {
        case UI_KEY_UP:    m += 1; break;
        case UI_KEY_DOWN:  m -= 1; break;
        case UI_KEY_RIGHT: m += 10; break;
        case UI_KEY_LEFT:  m -= 10; break;
        case UI_KEY_OK:
            tune(ui, m, -1, -1);
            ui->freq_edit = 0;
            return;
        case UI_KEY_ESC:
            ui->freq_edit = 0;
            return;
        default: return;
        }
        if (m < UI_FREQ_MIN_MHZ) m = UI_FREQ_MIN_MHZ;
        if (m > UI_FREQ_MAX_MHZ) m = UI_FREQ_MAX_MHZ;
        ui->freq_edit_mhz = m;
        return;
    }
    switch (key) {
    case UI_KEY_UP:
        if (ui->pc_row == 11) {
            int b, c;
            if (ui->pc_fresh && ui_cur_channel(ui, ui_cur_khz(ui), &b, &c)) {
                ui->pc_row = b;              /* first UP after opening: onto the tuned channel */
                ui->pc_col = c;
            } else {
                ui->pc_row = 10;
            }
            ui->pc_fresh = 0;
        }
        else if (ui->pc_row == 0) { ui->pc_row = 11; ui->pc_btn = ui->pc_col * 3 / 8; }
        else ui->pc_row--;
        break;
    case UI_KEY_DOWN:
        if (ui->pc_row == 11) { ui->pc_row = 0; ui->pc_fresh = 0; }
        else if (ui->pc_row == 10) { ui->pc_row = 11; ui->pc_btn = ui->pc_col * 3 / 8; }
        else ui->pc_row++;
        break;
    case UI_KEY_LEFT:
        if (ui->pc_row == 11) { if (ui->pc_btn > 0) ui->pc_btn--; }
        else if (ui->pc_col > 0) ui->pc_col--;
        break;
    case UI_KEY_RIGHT:
        if (ui->pc_row == 11) { if (ui->pc_btn < 2) ui->pc_btn++; }
        else if (ui->pc_col < 7) ui->pc_col++;
        break;
    case UI_KEY_OK:
        if (ui->pc_row < 11) {
            tune(ui, ui_channel_khz(ui->pc_row, ui->pc_col) / 1000, ui->pc_row, ui->pc_col);
        } else if (ui->pc_btn == 0) {
            search_start(ui);
        } else if (ui->pc_btn == 1) {
            ui->freq_edit = 1;
            ui->freq_edit_mhz = (ui_cur_khz(ui) + 500) / 1000;
        } else {
            ui->state = ST_MENU;
            menu_safe_rows(ui);
            if (ui->ops.rec_count && ui->ops.rec_info) ui->rec_n = ui->ops.rec_count(ui->user);
            ui->editing = 0;
            ui->details = 0;
            ui->hd_armed = 0;
        }
        break;
    case UI_KEY_ESC:
        ui->state = ST_LIVE;
        break;
    case UI_KEY_REC:
        rec_toggle(ui);
        break;
    }
}

/* ------------------------------------------------------------------ menu */

static const ui_row_t *menu_row(const ui_t *ui)
{
    const ui_tab_t *t = &ui_tabs[ui->tab];
    return &t->rows[ui->sel[ui->tab]];
}

static int first_selectable(int tab)
{
    for (int i = 0; i < ui_tabs[tab].nrows; i++)
        if (ui_row_selectable(&ui_tabs[tab].rows[i])) return i;
    return 0;
}

static void menu_move(ui_t *ui, int dir)
{
    const ui_tab_t *t = &ui_tabs[ui->tab];
    int i = ui->sel[ui->tab];
    for (int n = 0; n < t->nrows; n++) {
        i = (i + dir + t->nrows) % t->nrows;
        if (ui_row_selectable(&t->rows[i]) && ui_row_visible(ui, &t->rows[i])) break;
    }
    ui->sel[ui->tab] = i;
}

/* current value of a channel-type row, for editing */
static void chan_rows_state(ui_t *ui, int *band, int *ch)
{
    int khz = ui->val[UI_SET_FREQ_MHZ] * 1000;
    if (!ui_cur_channel(ui, khz, band, ch)) nearest_channel(khz, band, ch);
}

static void out_step(ui_t *ui, const ui_row_t *r, int up);

static void edit_step(ui_t *ui, const ui_row_t *r, int up, int big)
{
    int b, c;
    switch (r->kind) {
    case ROW_SET:
        set_value(ui, r->id, set_step_n(r->id, ui->val[r->id], up, big));
        break;
    case ROW_BAND:
        chan_rows_state(ui, &b, &c);
        b = (b + (up ? -1 : 1) + UI_BANDS) % UI_BANDS;       /* list drawn in table order: UP = previous */
        tune(ui, ui_channel_khz(b, c) / 1000, b, c);
        break;
    case ROW_CHAN:
        chan_rows_state(ui, &b, &c);
        c = up ? (c < 7 ? c + 1 : 7) : (c > 0 ? c - 1 : 0);  /* numbers: higher drawn above */
        tune(ui, ui_channel_khz(b, c) / 1000, b, c);
        break;
    case ROW_RES:
    case ROW_RATE:
        out_step(ui, r, up);            /* nothing is applied before OK */
        break;
    case ROW_FREQ: {
        int m = ui->val[UI_SET_FREQ_MHZ] + (up ? 1 : -1) * (big ? 10 : 1);
        if (m < UI_FREQ_MIN_MHZ) m = UI_FREQ_MIN_MHZ;
        if (m > UI_FREQ_MAX_MHZ) m = UI_FREQ_MAX_MHZ;
        if (m != ui->val[UI_SET_FREQ_MHZ]) tune(ui, m, -1, -1);
        break;
    }
    }
}

static void edit_begin(ui_t *ui, const ui_row_t *r)
{
    ui->editing = 1;
    if (r->kind == ROW_SET) {
        ui->edit_old = ui->val[r->id];
    } else if (r->kind == ROW_RES || r->kind == ROW_RATE) {
        out_effective(ui, &ui->oe_w, &ui->oe_h, &ui->oe_mhz);
    } else {
        ui->edit_old = ui->val[UI_SET_FREQ_MHZ];
        ui->edit_old_band = ui->val[UI_SET_BAND];
        ui->edit_old_ch = ui->val[UI_SET_CHANNEL];
    }
}

static void edit_cancel(ui_t *ui, const ui_row_t *r)
{
    ui->editing = 0;
    if (r->kind == ROW_RES || r->kind == ROW_RATE) {
        /* nothing was applied */
    } else if (r->kind == ROW_SET) {
        set_value(ui, r->id, ui->edit_old);
    } else if (ui->val[UI_SET_FREQ_MHZ] != ui->edit_old || ui->val[UI_SET_BAND] != ui->edit_old_band ||
               ui->val[UI_SET_CHANNEL] != ui->edit_old_ch) {
        tune(ui, ui->edit_old, ui->edit_old_band, ui->edit_old_ch);
    }
}

/* picture presets: the chosen slot gets the picture settings it holds (ui_slot_ids), or gives them back */
static void slot_msg(ui_t *ui, int m) { ui->slot_msg = m; ui->slot_msg_until = ui->now + MSG_MS; }
static void slot_save(ui_t *ui)
{
    const int n = ui->val[UI_SET_PIC_SLOT] - 1;
    if (n < 0 || n >= UI_SLOTS) return;
    for (int m = 0; m < UI_SLOT_N; m++) ui->slots.val[n][ui_slot_ids[m]] = ui->val[ui_slot_ids[m]];
    ui->slots.used[n] = 1;
    mark_change(ui);
    slot_msg(ui, 1);
}
static void slot_load(ui_t *ui)
{
    const int n = ui->val[UI_SET_PIC_SLOT] - 1;
    if (n < 0 || n >= UI_SLOTS) return;
    if (!ui->slots.used[n]) { slot_msg(ui, 3); return; }
    for (int m = 0; m < UI_SLOT_N; m++) {
        const int id = ui_slot_ids[m], v = ui->slots.val[n][id];
        if (set_valid(id, v) && v != ui->val[id]) set_value(ui, id, v);
    }
    slot_msg(ui, 2);
}

static void reset_picture(ui_t *ui)
{
    for (int i = 0; i < UI_SET_COUNT; i++)
        if (ui_setdesc[i].picture) set_value(ui, i, ui_setdesc[i].def);
    action(ui, UI_ACT_RESET_PICTURE);
}

/* PRESETS > Goggle look: the picture rows set to a look measured against two goggle receivers (an ImmersionRC
 * rapidFIRE and an RX5808 EVO) on a tester's side-by-side recording of the same transmitter (2026-11-30): the level
 * colour fix (the largest difference there: pink bright walls), colour 115 %, sharpness HIGH (their edges 270 - 290
 * ns against 330), the White level at 110 IRE (their bright parts did not blow out) and gamma 0.95 (their mid-tones a
 * little darker). The rest at the standard; the screen rows are left alone. Reset picture goes back. */
static const struct { int id, v; } goggle_look[] = {
    { UI_SET_BRIGHTNESS, 0 }, { UI_SET_CONTRAST, 100 }, { UI_SET_SATURATION, 115 }, { UI_SET_HUE, 0 }, { UI_SET_GAMMA, 95 },
    { UI_SET_BLACK_LEVEL, UI_AUTO }, { UI_SET_WHITE_LEVEL, 110 }, { UI_SET_HIGHLIGHTS, 1 }, { UI_SET_COLOUR_TEMP, 0 },
    { UI_SET_TINT, 0 }, { UI_SET_LEVEL_FIX, 1 }, { UI_SET_SHARPNESS, 3 }, { UI_SET_NOISE_REDUCTION, 1 }, { UI_SET_COLOUR, 1 },
};
static void goggle_set(ui_t *ui)
{
    for (unsigned m = 0; m < sizeof goggle_look / sizeof goggle_look[0]; m++)
        if (ui->val[goggle_look[m].id] != goggle_look[m].v) set_value(ui, goggle_look[m].id, goggle_look[m].v);
    action(ui, UI_ACT_GOGGLE_LOOK);
    slot_msg(ui, 4);
}

/* an edit key: 1 when it has been held for a while (KEY_FAST_AFTER repeats in a row; a new press starts again) */
static int key_held(ui_t *ui)
{
    ui->key_run = ui->key_rep ? ui->key_run + 1 : 0;
    return ui->key_run > KEY_FAST_AFTER;
}

/* ------------------------------------------------------------------ display modes */

#define MHZ_TOL 20      /* rates closer than this (mHz) are the same rate */

static int mhz_eq(int a, int b) { return a - b <= MHZ_TOL && b - a <= MHZ_TOL; }

int out_res_list(const ui_t *ui, int *w, int *h)
{
    int n = 0;
    for (int i = 0; i < ui->nmodes; i++) {
        const ui_out_mode_t *m = &ui->modes[i];
        if (m->w <= 0 || m->h <= 0) continue;
        int k, dup = 0;
        for (k = 0; k < n; k++)
            if (w[k] == m->w && h[k] == m->h) { dup = 1; break; }
        if (dup) continue;
        /* insert, largest area first (then wider first) */
        long long a = (long long)m->w * m->h;
        for (k = n; k > 0; k--) {
            long long b = (long long)w[k - 1] * h[k - 1];
            if (b > a || (b == a && w[k - 1] >= m->w)) break;
            if (k < OUT_MAX_RES) { w[k] = w[k - 1]; h[k] = h[k - 1]; }
        }
        if (k < OUT_MAX_RES) {
            w[k] = m->w;
            h[k] = m->h;
            if (n < OUT_MAX_RES) n++;
        }
    }
    return n;
}

/* resolution that "0x0" (AUTO) stands for: the one in use */
static void out_resolve(const ui_t *ui, int *w, int *h)
{
    if (*w <= 0 || *h <= 0) { *w = ui->st.out_w; *h = ui->st.out_h; }
}

int out_rate_list(const ui_t *ui, int w, int h, int *mhz)
{
    int n = 0;
    out_resolve(ui, &w, &h);
    for (int i = 0; i < ui->nmodes; i++) {
        const ui_out_mode_t *m = &ui->modes[i];
        if (m->w != w || m->h != h || m->millihz <= 0) continue;
        int k, dup = 0;
        for (k = 0; k < n; k++)
            if (mhz_eq(mhz[k], m->millihz)) { dup = 1; break; }
        if (dup || n == OUT_MAX_RATES) continue;
        for (k = n; k > 0 && mhz[k - 1] > m->millihz; k--) mhz[k] = mhz[k - 1];   /* ascending */
        mhz[k] = m->millihz;
        n++;
    }
    return n;
}

static int res_offered(const ui_t *ui, int w, int h)
{
    for (int i = 0; i < ui->nmodes; i++)
        if (ui->modes[i].w == w && ui->modes[i].h == h) return 1;
    return 0;
}

static int rate_offered(const ui_t *ui, int w, int h, int mhz)
{
    int r[OUT_MAX_RATES];
    int n = out_rate_list(ui, w, h, r);
    for (int i = 0; i < n; i++)
        if (mhz_eq(r[i], mhz)) return 1;
    return 0;
}

/* the stored mode as far as the connected display offers it; the stored values are not changed */
void out_effective(const ui_t *ui, int *w, int *h, int *mhz)
{
    *w = ui->val[UI_SET_OUT_W];
    *h = ui->val[UI_SET_OUT_H];
    *mhz = ui->val[UI_SET_OUT_MILLIHZ];
    if (*w <= 0 || *h <= 0) *w = *h = 0;
    if (*w && !res_offered(ui, *w, *h)) { *w = *h = *mhz = 0; return; }
    if (*mhz && !rate_offered(ui, *w, *h, *mhz)) *mhz = 0;
}

void out_res_label(int w, int h, char *buf, int n)
{
    if (w <= 0 || h <= 0) snprintf(buf, (size_t)n, "AUTO");
    else snprintf(buf, (size_t)n, "%dx%d", w, h);
}

void out_rate_label(int mhz, char *buf, int n)
{
    if (mhz <= 0) snprintf(buf, (size_t)n, "AUTO");
    else if (mhz % 1000 == 0) snprintf(buf, (size_t)n, "%d Hz", mhz / 1000);
    else snprintf(buf, (size_t)n, "%.2f Hz", mhz / 1000.0);
}

static int out_apply(ui_t *ui, int w, int h, int mhz)
{
    if (!ui->ops.out_apply) return -1;
    return ui->ops.out_apply(ui->user, w, h, mhz);
}

/* read the display's modes, keep an open edit valid, and put the stored mode back on the screen */
static void out_read_modes(ui_t *ui)
{
    ui->modes_read = 1;
    ui->modes_gen_seen = ui->st.out_modes_gen;
    int n = ui->ops.out_modes(ui->user, ui->modes, UI_OUT_MAX_MODES);
    ui->nmodes = n < 0 ? 0 : (n > UI_OUT_MAX_MODES ? UI_OUT_MAX_MODES : n);
    ui->oc_active = 0;                 /* a mode waiting for OK belonged to the old list: the stored one stays */
    if (ui->editing) {
        if (ui->oe_w && !res_offered(ui, ui->oe_w, ui->oe_h)) ui->oe_w = ui->oe_h = 0;
        if (ui->oe_mhz && !rate_offered(ui, ui->oe_w, ui->oe_h, ui->oe_mhz)) ui->oe_mhz = 0;
    }
    ui->dirty = 1;
    if (ui->ht_active) {               /* (a screen that re-plugs on a mode change: the mode on trial stays) */
        const ui_out_mode_t *t = &ui->ht_list[ui->ht_i];
        out_apply(ui, t->w, t->h, t->millihz);
    } else if (ui->nmodes > 0) {
        int w, h, m;
        out_effective(ui, &w, &h, &m);
        out_apply(ui, w, h, m);
    }
}

/* step the edited Resolution / Refresh rate row; lists are drawn AUTO first, UP = the entry above */
static void out_step(ui_t *ui, const ui_row_t *r, int up)
{
    if (r->kind == ROW_RES) {
        int w[OUT_MAX_RES], h[OUT_MAX_RES];
        int n = out_res_list(ui, w, h), i = 0;          /* 0 = AUTO, k+1 = entry k */
        for (int k = 0; k < n; k++)
            if (w[k] == ui->oe_w && h[k] == ui->oe_h) i = k + 1;
        i += up ? -1 : 1;
        if (i < 0) i = 0;
        if (i > n) i = n;
        ui->oe_w = i ? w[i - 1] : 0;
        ui->oe_h = i ? h[i - 1] : 0;
        if (ui->oe_mhz && !rate_offered(ui, ui->oe_w, ui->oe_h, ui->oe_mhz)) ui->oe_mhz = 0;   /* rate falls back */
    } else {
        int m[OUT_MAX_RATES];
        int n = out_rate_list(ui, ui->oe_w, ui->oe_h, m), i = 0;
        for (int k = 0; k < n; k++)
            if (mhz_eq(m[k], ui->oe_mhz)) i = k + 1;
        i += up ? -1 : 1;
        if (i < 0) i = 0;
        if (i > n) i = n;
        ui->oe_mhz = i ? m[i - 1] : 0;
    }
}

static void out_msg(ui_t *ui)
{
    ui->out_msg = 1;
    ui->out_msg_until = ui->now + MSG_MS;
}

/* OK on an edited Resolution / Refresh rate row: set the mode, then ask to keep it */
static void out_commit(ui_t *ui)
{
    int w, h, m;
    ui->editing = 0;
    out_effective(ui, &w, &h, &m);
    if (ui->oe_w == w && ui->oe_h == h && mhz_eq(ui->oe_mhz, m)) return;
    if (out_apply(ui, ui->oe_w, ui->oe_h, ui->oe_mhz) != 0) {
        out_msg(ui);
        out_apply(ui, w, h, m);        /* make sure the old mode is back */
        return;
    }
    ui->oc_active = 1;
    ui->oc_until = ui->now + OUT_CONFIRM_MS;
    ui->oc_old[0] = w; ui->oc_old[1] = h; ui->oc_old[2] = m;
    ui->oc_new[0] = ui->oe_w; ui->oc_new[1] = ui->oe_h; ui->oc_new[2] = ui->oe_mhz;
}

static void out_keep(ui_t *ui)
{
    ui->oc_active = 0;
    ui->val[UI_SET_OUT_W] = ui->oc_new[0];
    ui->val[UI_SET_OUT_H] = ui->oc_new[1];
    ui->val[UI_SET_OUT_MILLIHZ] = ui->oc_new[2];
    mark_change(ui);
}

static void out_revert(ui_t *ui)
{
    ui->oc_active = 0;
    out_apply(ui, ui->oc_old[0], ui->oc_old[1], ui->oc_old[2]);
}

/* SIGNAL > HDMI test: the receiver's modes for this screen, best first, each set and shown for OUT_CONFIRM_MS with
   "Keep this one?"; OK keeps it (stored as the Resolution / Refresh rate), RIGHT / DOWN the next at once, ESC stops;
   after the last, or ESC, the mode before is set again (a screen that shows nothing at some mode needs no key) */
static void ht_msg(ui_t *ui, int m)
{
    ui->ht_msg = m;
    ui->ht_msg_until = ui->now + MSG_MS;
    ui->dirty = 1;
}
static void ht_end(ui_t *ui, int kept)
{
    ui->ht_active = 0;
    if (kept) {
        const ui_out_mode_t *t = &ui->ht_list[ui->ht_i];
        ui->val[UI_SET_OUT_W] = t->w;
        ui->val[UI_SET_OUT_H] = t->h;
        ui->val[UI_SET_OUT_MILLIHZ] = t->millihz;
        mark_change(ui);
        ht_msg(ui, 1);
    } else {
        out_apply(ui, ui->ht_old[0], ui->ht_old[1], ui->ht_old[2]);
        ht_msg(ui, 2);
    }
}
static void ht_try(ui_t *ui, int i)    /* mode i or the next that can be set; none left: back to the one before */
{
    for (; i < ui->ht_n; i++) {
        const ui_out_mode_t *t = &ui->ht_list[i];
        if (out_apply(ui, t->w, t->h, t->millihz) == 0) {
            ui->ht_i = i;
            ui->ht_until = ui->now + OUT_CONFIRM_MS;
            ui->dirty = 1;
            return;
        }
    }
    ht_end(ui, 0);
}
static void ht_start(ui_t *ui)
{
    if (!ui->ops.out_candidates) return;
    int n = ui->ops.out_candidates(ui->user, ui->ht_list, HT_MAX);
    ui->ht_n = n < 0 ? 0 : n > HT_MAX ? HT_MAX : n;
    if (!ui->ht_n) { ht_msg(ui, 3); return; }
    out_effective(ui, &ui->ht_old[0], &ui->ht_old[1], &ui->ht_old[2]);
    ui->ht_active = 1;
    ui->ht_msg = 0;
    ht_try(ui, 0);
}

static void rec_open(ui_t *ui);

static void key_menu(ui_t *ui, ui_key_t key)
{
    const ui_row_t *r = menu_row(ui);
    if (ui->oc_active) {               /* "Keep this display mode?": only OK and ESC count */
        if (key == UI_KEY_OK) out_keep(ui);
        else if (key == UI_KEY_ESC) out_revert(ui);
        return;
    }
    if (ui->ht_active) {               /* HDMI test: OK keeps, RIGHT / DOWN the next one, ESC stops */
        if (key == UI_KEY_OK) ht_end(ui, 1);
        else if (key == UI_KEY_ESC) ht_end(ui, 0);
        else if (key == UI_KEY_RIGHT || key == UI_KEY_DOWN) ht_try(ui, ui->ht_i + 1);
        return;
    }
    if (key == UI_KEY_REC) {
        rec_toggle(ui);
        return;
    }
    if (ui->editing) {
        /* UP / DOWN one step, LEFT / RIGHT the row's big step (Frequency: 10 MHz; numbers: e.g. 10 levels); a held UP
           or DOWN takes the big step too after a few repeats */
        const int held = key_held(ui);
        switch (key) {
        case UI_KEY_UP:    edit_step(ui, r, 1, held); break;
        case UI_KEY_DOWN:  edit_step(ui, r, 0, held); break;
        case UI_KEY_RIGHT: if (r->kind == ROW_FREQ || r->kind == ROW_SET) edit_step(ui, r, 1, 1); break;
        case UI_KEY_LEFT:  if (r->kind == ROW_FREQ || r->kind == ROW_SET) edit_step(ui, r, 0, 1); break;
        case UI_KEY_OK:
            if (r->kind == ROW_RES || r->kind == ROW_RATE) out_commit(ui);
            else ui->editing = 0;
            break;
        case UI_KEY_ESC:   edit_cancel(ui, r); break;
        default: break;
        }
        return;
    }
    switch (key) {
    case UI_KEY_UP:
    case UI_KEY_DOWN:
        ui->hd_armed = 0;
        ui->details = 0;
        menu_move(ui, key == UI_KEY_UP ? -1 : 1);
        break;
    case UI_KEY_LEFT:
    case UI_KEY_RIGHT: {
        const int d = key == UI_KEY_RIGHT ? 1 : -1;
        int t = ui->tab + d;
        while (t >= 0 && t < UI_NTABS && !ui_tab_visible(ui, t)) t += d;    /* (basic menu: past a tab with no row) */
        if (t >= 0 && t < UI_NTABS) {
            ui->tab = t;
            ui->hd_armed = 0;
            ui->details = 0;
        }
        break;
    }
    case UI_KEY_OK:
        switch (r->kind) {
        case ROW_SET:
            if (ui_setdesc[r->id].choices && ui_setdesc[r->id].nchoices < 2) break;   /* fixed (Look) */
            edit_begin(ui, r);
            break;
        case ROW_BAND: case ROW_CHAN: case ROW_FREQ: case ROW_RES: case ROW_RATE:
            edit_begin(ui, r);
            break;
        case ROW_ACTION:
            switch (r->id) {
            case ACT_SEARCH: search_start(ui); break;
            case ACT_RESET:  reset_picture(ui); break;
            case ACT_SLOT_SAVE: slot_save(ui); break;
            case ACT_SLOT_LOAD: slot_load(ui); break;
            case ACT_GOGGLE: goggle_set(ui); break;
            case ACT_RECORD: rec_toggle(ui); break;
            case ACT_DETAILS: ui->details = !ui->details; break;
            case ACT_HDMI_TEST: ht_start(ui); break;
            case ACT_RECORDINGS: rec_open(ui); break;
            case ACT_DIAG:                              /* (one at a time: OK does nothing while one runs) */
                if (ui->st.diag != 1 && ui->st.diag != 2) { ui->st.diag = 1; ui->st.diag_msg = NULL; ui->diag_msg[0] = 0; action(ui, UI_ACT_DIAG_CAPTURE); }
                break;
            case ACT_BACK_HD:
                if (ui->hd_armed && (int)(ui->now - ui->hd_until) < 0) {
                    ui->hd_armed = 0;
                    action(ui, UI_ACT_BACK_TO_HD);
                } else {
                    ui->hd_armed = 1;
                    ui->hd_until = ui->now + HD_ARM_MS;
                }
                break;
            }
            break;
        default: break;
        }
        break;
    case UI_KEY_ESC:
        if (ui->hd_armed) ui->hd_armed = 0;
        else if (ui->details) ui->details = 0;
        else panel_open(ui, 0);
        break;
    default: break;
    }
}

/* ------------------------------------------------------------------ search */

static void search_leave(ui_t *ui, int khz)
{
    ui->state = ST_LIVE;
    tune_khz(ui, khz);
}

static void key_search(ui_t *ui, ui_key_t key)
{
    int n = ui->st.n_found;
    if (n > 8) n = 8;
    switch (key) {
    case UI_KEY_UP:
        if (ui->s_sel > 0) ui->s_sel--;
        if (ui->s_sel < n) ui->s_sel_khz = ui->st.found[ui->s_sel].khz;
        break;
    case UI_KEY_DOWN:
        if (ui->s_sel < n - 1) ui->s_sel++;
        if (ui->s_sel < n) ui->s_sel_khz = ui->st.found[ui->s_sel].khz;
        break;
    case UI_KEY_OK:
        if (ui->s_sel < n) {
            int khz = ui->st.found[ui->s_sel].khz;
            if (ui->s_phase == SP_RUNNING) action(ui, UI_ACT_SEARCH_CANCEL);
            search_leave(ui, khz);
        }
        break;
    case UI_KEY_ESC:
        if (ui->s_phase == SP_RUNNING) action(ui, UI_ACT_SEARCH_CANCEL);
        search_leave(ui, ui->s_old_khz);
        break;
    default:          /* LEFT/RIGHT nothing, REC nothing (no picture to record) */
        break;
    }
}

/* ------------------------------------------------------------------ recordings */

/* re-read the list: rec_count, then rec_info for each (newest first) */
static void rec_refresh(ui_t *ui)
{
    ui->rec_stale = 0;
    ui->nrecs = 0;
    if (!ui->ops.rec_count || !ui->ops.rec_info) return;
    int n = ui->ops.rec_count(ui->user);
    if (n < 0) n = 0;
    if (n > REC_MAX) n = REC_MAX;
    if (n > ui->recs_cap) {
        int cap = n < 64 ? 64 : n;
        ui_rec_info_t *p = realloc(ui->recs, (size_t)cap * sizeof *p);
        if (!p) n = ui->recs_cap;
        else { ui->recs = p; ui->recs_cap = cap; }
    }
    for (int i = 0; i < n; i++) {
        ui_rec_info_t *r = &ui->recs[i];
        memset(r, 0, sizeof *r);
        if (ui->ops.rec_info(ui->user, i, r) != 0) {
            snprintf(r->name, sizeof r->name, "?");
            r->seconds = r->size_mb = -1;
        }
        r->name[sizeof r->name - 1] = 0;
    }
    ui->nrecs = n;
    ui->rec_n = n;
    if (ui->rl_sel >= n) ui->rl_sel = n > 0 ? n - 1 : 0;
    if (ui->rl_first > ui->rl_sel) ui->rl_first = ui->rl_sel;
    if (ui->rl_sel >= ui->rl_first + REC_VISIBLE) ui->rl_first = ui->rl_sel - REC_VISIBLE + 1;
    ui->dirty = 1;
}

static void rec_open(ui_t *ui)
{
    ui->state = ST_RECORDINGS;
    ui->rl_sel = 0;
    ui->rl_first = 0;
    ui->del_armed = 0;
    rec_refresh(ui);
}

static void rec_move(ui_t *ui, int d)
{
    int i = ui->rl_sel + d;
    if (i < 0) i = 0;
    if (i > ui->nrecs - 1) i = ui->nrecs - 1;
    if (i < 0) i = 0;
    ui->rl_sel = i;
    if (ui->rl_sel < ui->rl_first) ui->rl_first = ui->rl_sel;
    if (ui->rl_sel >= ui->rl_first + REC_VISIBLE) ui->rl_first = ui->rl_sel - REC_VISIBLE + 1;
}

static void player_bar(ui_t *ui) { ui->pl_bar_until = ui->now + PLAYER_BAR_MS; }

static void play_failed(ui_t *ui)
{
    ui->rl_msg = 1;
    ui->rl_msg_until = ui->now + MSG_MS;
}

static void key_recordings(ui_t *ui, ui_key_t key)
{
    int armed = ui->del_armed && (int)(ui->now - ui->del_until) < 0;
    ui->del_armed = 0;                         /* any key but a second REC cancels the question */
    switch (key) {
    case UI_KEY_UP:   rec_move(ui, -1); break;
    case UI_KEY_DOWN: rec_move(ui, 1); break;
    case UI_KEY_OK:
        if (ui->nrecs > 0 && ui->ops.rec_play) {
            ui->rl_msg = 0;
            if (ui->ops.rec_play(ui->user, ui->rl_sel) != 0) {
                play_failed(ui);                   /* stay on the list */
                break;
            }
            ui->pl_info = ui->recs[ui->rl_sel];
            ui->state = ST_PLAYER;
            ui->pl_saw = 0;
            ui->pl_paused = 0;
            ui->pl_last_st_paused = 0;
            ui->pl_start = ui->now;
            player_bar(ui);
        }
        break;
    case UI_KEY_REC:          /* on this screen REC deletes the selected recording (asks once more) */
        if (ui->nrecs == 0 || !ui->ops.rec_delete) break;
        if (armed) {
            ui->ops.rec_delete(ui->user, ui->rl_sel);
            rec_refresh(ui);
        } else {
            ui->del_armed = 1;
            ui->del_until = ui->now + DEL_ARM_MS;
        }
        break;
    case UI_KEY_ESC:
        if (!armed) ui->state = ST_MENU;       /* with the question up, ESC only cancels it */
        break;
    default:
        break;
    }
}

static void player_cmd(ui_t *ui, int cmd, int arg)
{
    if (ui->ops.player) ui->ops.player(ui->user, cmd, arg);
}

static void player_leave(ui_t *ui)
{
    ui->state = ST_RECORDINGS;
    ui->del_armed = 0;
    if (ui->rec_stale) rec_refresh(ui);
}

static void key_player(ui_t *ui, ui_key_t key)
{
    player_bar(ui);
    switch (key) {
    case UI_KEY_OK:
        ui->pl_paused = !ui->pl_paused;
        player_cmd(ui, UI_PLAYER_PAUSE, ui->pl_paused);
        break;
    case UI_KEY_LEFT:  player_cmd(ui, UI_PLAYER_SEEK, -10); break;
    case UI_KEY_RIGHT: player_cmd(ui, UI_PLAYER_SEEK, 10); break;
    case UI_KEY_UP:    player_cmd(ui, UI_PLAYER_SEEK, 60); break;
    case UI_KEY_DOWN:  player_cmd(ui, UI_PLAYER_SEEK, -60); break;
    case UI_KEY_ESC:
        player_cmd(ui, UI_PLAYER_STOP, 0);
        player_leave(ui);
        break;
    default:           /* REC does nothing while playing */
        break;
    }
}

/* ------------------------------------------------------------------ public: keys and ticks */

void ui_key(ui_t *ui, ui_key_t key, unsigned now_ms)
{
    ui->key_rep = ((int)key & UI_KEY_REPEAT) != 0;
    key = (ui_key_t)((int)key & ~UI_KEY_REPEAT);
    clock_now(ui, now_ms);
    if (ui->state == ST_START) ui->state = ST_LIVE;     /* any key ends the start screen */
    switch (ui->state) {
    case ST_LIVE:
        if (key == UI_KEY_OK) {
            panel_open(ui, 1);
        } else {
            if (key == UI_KEY_REC) rec_toggle(ui);
            else banner_show(ui, key == UI_KEY_ESC);   /* arrows change nothing, they only show the banner;
                                                          ESC shows it even with Banner OFF */
        }
        break;
    case ST_CHANNELS: key_channels(ui, key); break;
    case ST_MENU:     key_menu(ui, key); break;
    case ST_SEARCH:   key_search(ui, key); break;
    case ST_RECORDINGS: key_recordings(ui, key); break;
    case ST_PLAYER:   key_player(ui, key); break;
    }
    if (ui->state == ST_MENU) menu_fix_sel(ui);
    ui->dirty = 1;
    ui_build_view(ui);
}

static void copy_state(ui_t *ui, const ui_state_t *st)
{
    ui->st = *st;
    snprintf(ui->radio_image, sizeof ui->radio_image, "%s", st->radio_image ? st->radio_image : "");
    snprintf(ui->version, sizeof ui->version, "%s", st->version ? st->version : "");
    ui->st.radio_image = ui->radio_image;
    ui->st.version = ui->version;
    snprintf(ui->display_hint, sizeof ui->display_hint, "%s", st->display_hint ? st->display_hint : "");
    ui->st.display_hint = ui->display_hint;
    snprintf(ui->antenna_hint, sizeof ui->antenna_hint, "%s", st->antenna_hint ? st->antenna_hint : "");
    ui->st.antenna_hint = ui->antenna_hint;
    snprintf(ui->diag_msg, sizeof ui->diag_msg, "%s", st->diag_msg ? st->diag_msg : "");
    ui->st.diag_msg = ui->diag_msg;
    snprintf(ui->screen_name, sizeof ui->screen_name, "%s", st->screen_name ? st->screen_name : "");
    ui->st.screen_name = st->screen_name ? ui->screen_name : NULL;
    snprintf(ui->screen_why, sizeof ui->screen_why, "%s", st->screen_why ? st->screen_why : "");
    ui->st.screen_why = ui->screen_why;
    if (ui->st.n_found < 0) ui->st.n_found = 0;
    if (ui->st.n_found > 8) ui->st.n_found = 8;
    ui->have_st = 1;
}

int ui_tick(ui_t *ui, const ui_state_t *st, unsigned now_ms)
{
    clock_now(ui, now_ms);
    unsigned dt = now_ms - ui->last_tick;
    ui->last_tick = now_ms;
    int first = !ui->have_st;
    int was_locked = first ? 1 : ui->st.locked;
    int was_recording = ui->st.recording;
    if (st) copy_state(ui, st);
    const ui_state_t *s = &ui->st;

    if (!first && !s->recording != !was_recording) banner_show(ui, 1);   /* recording started or stopped */

    if (ui->ops.out_modes && ui->ops.out_apply && (!ui->modes_read || s->out_modes_gen != ui->modes_gen_seen))
        out_read_modes(ui);
    if (ui->oc_active && (int)(now_ms - ui->oc_until) >= 0) {   /* no OK within 10 s: undo */
        out_revert(ui);
        ui->dirty = 1;
    }
    if (ui->out_msg && (int)(now_ms - ui->out_msg_until) >= 0) {
        ui->out_msg = 0;
        ui->dirty = 1;
    }
    if (ui->ht_active && (int)(now_ms - ui->ht_until) >= 0) ht_try(ui, ui->ht_i + 1);   /* no OK within 10 s: the next */
    if (ui->ht_msg && !ui->ht_active && (int)(now_ms - ui->ht_msg_until) >= 0) {
        ui->ht_msg = 0;
        ui->dirty = 1;
    }

    if (ui->state == ST_MENU) {
        int before = ui->sel[ui->tab];
        menu_fix_sel(ui);
        if (ui->sel[ui->tab] != before) ui->dirty = 1;
    }

    if (ui->state == ST_START && (int)(now_ms - ui->start_ms) >= START_MS) {
        ui->state = ST_LIVE;
        ui->dirty = 1;
    }

    /* channel change reported by the receiver */
    if (ui_cur_khz(ui) != ui->prev_khz && ui->state != ST_SEARCH && ui->state != ST_PLAYER) {
        ui->prev_khz = ui_cur_khz(ui);
        banner_show(ui, 0);
    }

    /* lock tracking, NO SIGNAL, statistics for Signal details */
    if (s->locked) {
        if (!was_locked) ui->lock_since = now_ms;
        if (ui->nosig_shown) banner_show(ui, 0);       /* the lock came back */
        ui->nosig_shown = 0;
        if (dt < 5000) {
            if (s->antenna) ui->ms_b += dt;
            else ui->ms_a += dt;
        }
    } else {
        if (was_locked) {
            ui->lost_since = now_ms;
            if (ui->state != ST_SEARCH && ui->state != ST_PLAYER && !first) ui->drops++;
        }
        if ((int)(now_ms - ui->lost_since) > NOSIG_DELAY_MS) ui->nosig_shown = 1;
    }

    /* signal readout: at most 4 updates a second */
    if (s->cn_db != ui->cn_shown && (int)(now_ms - ui->cn_ms) >= CN_UPDATE_MS) {
        ui->cn_shown = s->cn_db;
        ui->cn_ms = now_ms;
    }

    if (ui->hd_armed && (int)(now_ms - ui->hd_until) >= 0) {
        ui->hd_armed = 0;
        ui->dirty = 1;
    }

    /* recordings changed: re-read what is on screen, otherwise read it when it is next shown */
    if (first) {
        ui->rec_changed_seen = s->rec_changed;
    } else if (s->rec_changed != ui->rec_changed_seen) {
        ui->rec_changed_seen = s->rec_changed;
        if (ui->state == ST_RECORDINGS) rec_refresh(ui);
        else {
            ui->rec_stale = 1;
            if (ui->state == ST_MENU && ui->ops.rec_count && ui->ops.rec_info) {
                ui->rec_n = ui->ops.rec_count(ui->user);
                ui->dirty = 1;
            }
        }
    }
    if (ui->state == ST_RECORDINGS && ui->del_armed && (int)(now_ms - ui->del_until) >= 0) {
        ui->del_armed = 0;
        ui->dirty = 1;
    }
    if (ui->state == ST_PLAYER) {
        if (s->playing) ui->pl_saw = 1;
        if (s->play_paused != ui->pl_last_st_paused) {   /* follow the player's own pause state */
            ui->pl_last_st_paused = s->play_paused;
            ui->pl_paused = s->play_paused;
        }
        if (ui->pl_saw && !s->playing) {                  /* end of the file */
            player_leave(ui);
            ui->dirty = 1;
        } else if (!ui->pl_saw && (int)(now_ms - ui->pl_start) >= PLAY_START_MS) {
            player_cmd(ui, UI_PLAYER_STOP, 0);           /* it never started: give up */
            player_leave(ui);
            play_failed(ui);
            ui->dirty = 1;
        }
    }
    if (ui->slot_msg && (int)(now_ms - ui->slot_msg_until) >= 0) { ui->slot_msg = 0; if (ui->state == ST_MENU) ui->dirty = 1; }
    if (ui->rl_msg && (int)(now_ms - ui->rl_msg_until) >= 0) {
        ui->rl_msg = 0;
        if (ui->state == ST_RECORDINGS) ui->dirty = 1;
    }

    if (ui->state == ST_SEARCH) {
        int n = s->n_found;
        if (s->searching) ui->s_saw = 1;
        int done = s->search_done < 0 ? 0 : (s->search_done > 96 ? 96 : s->search_done);
        if (ui->s_phase == SP_RUNNING) memcpy(ui->levels, s->search_level, (size_t)done);
        /* keep the selection on the same result when the list is re-sorted */
        if (ui->s_sel_khz) {
            for (int i = 0; i < n; i++)
                if (s->found[i].khz == ui->s_sel_khz) { ui->s_sel = i; break; }
        }
        if (ui->s_sel >= n) ui->s_sel = n > 0 ? n - 1 : 0;
        if (ui->s_phase == SP_RUNNING && ui->s_saw && !s->searching) {
            int good = -1;
            for (int i = 0; i < n; i++)
                if (s->found[i].has_picture) { good = i; break; }
            if (good >= 0) {
                ui->s_phase = SP_LIST;
                if (!ui->s_sel_khz) { ui->s_sel = good; ui->s_sel_khz = s->found[good].khz; }
            } else {
                ui->s_phase = SP_NOTHING;
                ui->s_nothing_until = now_ms + NOTHING_MS;
            }
            ui->dirty = 1;
        }
        if (ui->s_phase == SP_NOTHING && (int)(now_ms - ui->s_nothing_until) >= 0) {
            search_leave(ui, ui->s_old_khz);
            ui->dirty = 1;
        }
    }

    if (ui->save_pending && ui->path && (int)(now_ms - ui->change_ms) >= SAVE_DELAY_MS)
        if (ui_save_now(ui) != 0) ui->change_ms = now_ms;     /* failed: try again in 2 s */

    ui_build_view(ui);
    return ui->dirty || memcmp(&ui->v, &ui->drawn, sizeof ui->v) != 0;
}

/* ------------------------------------------------------------------ view snapshot */

void ui_build_view(ui_t *ui)
{
    ui_view_t *v = &ui->v;
    const ui_state_t *s = &ui->st;
    unsigned now = ui->now;
    memset(v, 0, sizeof *v);
    v->state = ui->state;
    v->khz = ui->state == ST_SEARCH ? ui->s_old_khz : ui_cur_khz(ui);

    int picture = ui->state == ST_LIVE || ui->state == ST_CHANNELS || ui->state == ST_MENU ||
                  ui->state == ST_RECORDINGS;     /* not ST_PLAYER: the picture is the recording */
    if (picture && ui->nosig_shown) {
        v->nosig = 1;
        v->nosig_secs = (int)((now - ui->lost_since) / 1000);
    }
    if (ui->state == ST_LIVE) {
        int mode = ui->val[UI_SET_BANNER];
        v->banner = mode == 2 || (ui->banner_on && (int)(now - ui->banner_until) < 0) || (v->nosig && mode != 0);
    }
    if (ui->state == ST_START) {
        int el = (int)(now - ui->start_ms);
        v->start_step = el < 0 ? 0 : (el >= START_MS ? 10 : el * 10 / START_MS);
    }
    int details = ui->state == ST_MENU && ui->details;
    if (v->banner || details) {
        v->cn = ui->cn_shown;
        v->antenna = s->antenna;
        v->pal = s->pal;
    }
    if (ui->state == ST_LIVE && !v->banner && s->recording && ui->val[UI_SET_REC_MARK]) v->rec_mark = 1;
    /* heat: the SoC near its 75 C trip, or the CPU clock capped (throttled): a mark in the live view, also over the banner */
    ui->heat_on = s->cpu_cap_mhz > 0 || s->temp_c >= 70 || (ui->heat_on && s->temp_c >= 67);
    if (ui->state == ST_LIVE && ui->heat_on) { v->heat = 1; v->heat_c = s->temp_c; v->heat_mhz = s->cpu_cap_mhz; }
    if (v->banner || v->rec_mark || ui->state == ST_CHANNELS || ui->state == ST_MENU || ui->state == ST_RECORDINGS) {
        v->rec = s->recording;
        v->rec_secs = s->recording ? s->rec_seconds : 0;
    }
    if (details) {
        unsigned tot = ui->ms_a + ui->ms_b;
        v->locked = s->locked;
        v->share_a = tot ? (int)((ui->ms_a * 100.0) / tot + 0.5) : -1;
        v->drops = ui->drops;
        v->lock_secs = s->locked ? (int)((now - ui->lock_since) / 1000) : 0;
    }
    if (ui->state == ST_MENU) {
        v->out_w = s->out_w;
        v->out_h = s->out_h;
        v->out_mhz = s->out_millihz;
        v->oc_active = ui->oc_active;
        if (ui->oc_active) {
            int left = (int)(ui->oc_until - now);
            v->oc_secs = left <= 0 ? 0 : (left + 999) / 1000;
        }
        v->out_msg = ui->out_msg;
        v->ht_active = ui->ht_active;
        v->ht_msg = ui->ht_msg;
        if (ui->ht_active) {
            int left = (int)(ui->ht_until - now);
            v->ht_secs = left <= 0 ? 0 : (left + 999) / 1000;
            v->ht_i = ui->ht_i; v->ht_n = ui->ht_n;
            v->ht_w = ui->ht_list[ui->ht_i].w; v->ht_h = ui->ht_list[ui->ht_i].h; v->ht_mhz = ui->ht_list[ui->ht_i].millihz;
        }
        if (ui->st.screen_name) {
            memcpy(v->screen_name, ui->screen_name, sizeof v->screen_name);
            memcpy(v->screen_why, ui->screen_why, sizeof v->screen_why);
        }
        memcpy(v->display_hint, ui->display_hint, sizeof v->display_hint);
        memcpy(v->antenna_hint, ui->antenna_hint, sizeof v->antenna_hint);
        v->dvr_free_mb = s->dvr_free_mb;
        v->temp_c = s->temp_c; v->radio_temp_c = s->radio_temp_c;
        memcpy(v->radio_image, ui->radio_image, sizeof v->radio_image);
        memcpy(v->version, ui->version, sizeof v->version);
        v->hd_armed = ui->hd_armed;
        v->slot_msg = ui->slot_msg;
        if (s->can_diag) { v->diag = s->diag; memcpy(v->diag_msg, ui->diag_msg, sizeof v->diag_msg); }
    }
    if (ui->state == ST_RECORDINGS) {
        v->del_armed = ui->del_armed;
        v->rl_msg = ui->rl_msg;
    }
    if (ui->state == ST_PLAYER) {
        v->pl_paused = ui->pl_paused;
        v->pl_bar = v->pl_paused || (int)(now - ui->pl_bar_until) < 0;
        if (v->pl_bar) {
            v->pl_secs = s->play_seconds;
            v->pl_total = s->play_total_seconds > 0 ? s->play_total_seconds : ui->pl_info.seconds;
        }
    }
    if (ui->state == ST_SEARCH) {
        v->phase = ui->s_phase;
        v->searching = s->searching;
        v->done = s->search_done < 0 ? 0 : (s->search_done > 96 ? 96 : s->search_done);
        v->total = s->search_total;
        v->search_khz = s->search_khz;
        v->n_found = s->n_found;
        for (int i = 0; i < v->n_found; i++) {
            v->found[i].khz = s->found[i].khz;
            v->found[i].cn_db = s->found[i].cn_db;
            v->found[i].pal = s->found[i].pal;
            v->found[i].has_picture = s->found[i].has_picture;
        }
        memcpy(v->level, ui->levels, sizeof v->level);
        if (ui->s_phase == SP_RUNNING) memset(v->level + v->done, 0, sizeof v->level - (size_t)v->done);
    }
}

void ui_draw(ui_t *ui, ui_surface_t *dst)
{
    ui_render(ui, dst);
    ui->drawn = ui->v;
    ui->dirty = 0;
}
