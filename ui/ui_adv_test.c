// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
/* PC test for SYSTEM > Advanced settings (the basic and the advanced menu).
 *   ui_adv_test OUTDIR [REFERENCE_HASHES]
 * The library's default (ui_set_advanced_toggle not called) is the menu as before, with no Advanced settings row:
 * ui_test.c checks and draws that one. This test turns the toggle on, as the receiver does, and checks
 *   - which rows the basic menu shows on every tab (Advanced settings OFF, the default), and that ON shows every
 *     row of the menu before plus the Advanced settings row, in the same order,
 *   - that the cursor never stops on a hidden row (stepping, wrapping, tabs, a row hidden under the cursor),
 *   - that hidden settings keep their values and their effect, Reset picture included,
 *   - the settings file: a beta9 file loads with Advanced OFF and its values, the toggle is saved and read back,
 *   - sections and tabs with no row left,
 * and renders every tab in both menus into OUTDIR (PNG), with their hashes compared to REFERENCE_HASHES.
 * Exit code 0 only if every check passes. */
#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE
#include "ui_internal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "third_party/stb_image_write.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

static int failures, checks;
#define CHECK(cond, ...) do { checks++; if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ------------------------------------------------------------------ fake receiver */

#define LOGN 4096
static struct { char kind; int a, b; } calls[LOGN];
static int ncalls;
static void op_tune(void *u, int khz) { (void)u; if (ncalls < LOGN) { calls[ncalls].kind = 'T'; calls[ncalls].a = khz; ncalls++; } }
static void op_set(void *u, int id, int v) { (void)u; if (ncalls < LOGN) { calls[ncalls].kind = 'S'; calls[ncalls].a = id; calls[ncalls].b = v; ncalls++; } }
static void op_act(void *u, int id) { (void)u; if (ncalls < LOGN) { calls[ncalls].kind = 'A'; calls[ncalls].a = id; ncalls++; } }
static int last_set(int id) { for (int i = ncalls - 1; i >= 0; i--) if (calls[i].kind == 'S' && calls[i].a == id) return calls[i].b; return -1000; }
static int count_set(int id) { int n = 0; for (int i = 0; i < ncalls; i++) n += calls[i].kind == 'S' && calls[i].a == id; return n; }

static int op_rcount(void *u) { (void)u; return 3; }
static int op_rinfo(void *u, int i, ui_rec_info_t *o)
{
    (void)u;
    snprintf(o->name, sizeof o->name, "AA_2026121%d_1530%02d.mp4", 9 - i, 10 + i);
    o->seconds = 95 + 40 * i; o->size_mb = 70 + 30 * i; o->mtime = 1797000000LL - 86400LL * i;
    return 0;
}
static int op_rplay(void *u, int i) { (void)u; (void)i; return 0; }
static void op_rdel(void *u, int i) { (void)u; (void)i; }
static void op_player(void *u, int c, int a) { (void)u; (void)c; (void)a; }
static const ui_out_mode_t modes[] = { { 1920, 1080, 60000 }, { 1920, 1080, 59940 }, { 1280, 720, 60000 }, { 1280, 720, 50000 } };
static int op_omodes(void *u, ui_out_mode_t *l, int max)
{
    (void)u;
    int n = (int)(sizeof modes / sizeof modes[0]);
    if (n > max) n = max;
    memcpy(l, modes, (size_t)n * sizeof *l);
    return n;
}
static int op_oapply(void *u, int w, int h, int m) { (void)u; (void)w; (void)h; (void)m; return 0; }
static int op_ocand(void *u, ui_out_mode_t *l, int max) { return op_omodes(u, l, max); }
/* every feature present: each row that can show does */
static const ui_ops_t ops_all = { .tune = op_tune, .setting = op_set, .action = op_act, .rec_count = op_rcount, .rec_info = op_rinfo,
                                  .rec_play = op_rplay, .rec_delete = op_rdel, .player = op_player, .out_modes = op_omodes,
                                  .out_apply = op_oapply, .out_candidates = op_ocand };

static ui_state_t st;
static unsigned T;
static void st_full(void)
{
    memset(&st, 0, sizeof st);
    st.khz = 5740000; st.locked = 1; st.cn_db = 31; st.antenna = 1; st.pal = 0;
    st.dvr_free_mb = 12600; st.temp_c = 47; st.radio_image = "OPEN8030 analog 0.3"; st.version = "0.1.0";
    st.can_force_antenna = 1; st.can_vsync_lock = 1; st.can_diag = 1; st.can_diversity = 1;
    st.out_w = 1920; st.out_h = 1080; st.out_millihz = 59940;
    st.screen_name = "DELL U2415"; st.screen_why = "AUTO 1920x1080 59.94 Hz (listed). Refresh Sync on (AUTO).";
}
static void key(ui_t *ui, ui_key_t k) { ui_key(ui, k, T); }
static void tick(ui_t *ui) { ui_tick(ui, &st, T); }
static void adv(ui_t *ui, unsigned ms) { unsigned end = T + ms; while (T < end) { T += 50; if (T > end) T = end; tick(ui); } }

/* a UI as the receiver makes it: ui_new, then the Advanced settings toggle on */
static ui_t *fresh(const char *path, int toggle)
{
    st_full();
    T = 1000;
    ncalls = 0;
    ui_t *ui = ui_new(&ops_all, NULL, path);
    if (toggle) ui_set_advanced_toggle(ui, 1);
    tick(ui);
    return ui;
}
static void open_menu(ui_t *ui)
{
    adv(ui, 2100);
    key(ui, UI_KEY_OK);                                         /* channel panel, cursor on FREQUENCY */
    key(ui, UI_KEY_RIGHT);                                      /* MENU */
    key(ui, UI_KEY_OK);
    tick(ui);
}
static void to_tab(ui_t *ui, int t)
{
    for (int i = 0; i < UI_NTABS && ui->tab > t; i++) key(ui, UI_KEY_LEFT);
    for (int i = 0; i < UI_NTABS && ui->tab < t; i++) key(ui, UI_KEY_RIGHT);
}
static const ui_row_t *cur(const ui_t *ui) { return &ui_tabs[ui->tab].rows[ui->sel[ui->tab]]; }
static int find_row(int tab, int kind, int id)
{
    for (int i = 0; i < ui_tabs[tab].nrows; i++) if (ui_tabs[tab].rows[i].kind == kind && ui_tabs[tab].rows[i].id == id) return i;
    return -1;
}
static void menu_goto(ui_t *ui, int tab, int kind, int id)
{
    to_tab(ui, tab);
    for (int i = 0; i < 40; i++) {
        if (cur(ui)->kind == kind && cur(ui)->id == id) return;
        key(ui, UI_KEY_DOWN);
    }
}
/* the labels the tab shows now, "|" between them (headers in brackets) */
static void shown(const ui_t *ui, int tab, char *buf, size_t n, int headers)
{
    buf[0] = 0;
    for (int i = 0; i < ui_tabs[tab].nrows; i++) {
        const ui_row_t *r = &ui_tabs[tab].rows[i];
        if (!ui_row_visible(ui, r) || (!headers && r->kind == ROW_HEADER)) continue;
        size_t l = strlen(buf);
        snprintf(buf + l, n - l, r->kind == ROW_HEADER ? "%s[%s]" : "%s%s", l ? "|" : "", r->label);
    }
}

/* ------------------------------------------------------------------ the basic menu, row by row */

static const char *const basic_rows[UI_NTABS] = {
    "Band|Channel|Frequency|[SEARCH]|Auto search|Search bands|[VIDEO]|Standard",
    "Brightness|Contrast|Saturation|Sharpness|[SCREEN]|Aspect|Mirror|Flip|[PRESETS]|Goggle look|Reset picture",
    "[ON SCREEN]|Banner|Signal readout|Without signal|[OUTPUT]|Display|Resolution|Refresh rate|Signal details",
    "Record|Recordings|Quality|When signal is lost|Space left|Recording mark",
    "Back to HD|Start-up|Menu side|Advanced settings|[INFO]|About|Temperature",
};

static void test_rows(void)
{
    char a[1024], b[1024];
    /* the library's default: the menu as before, no Advanced settings row, every tab */
    ui_t *ui = fresh(NULL, 0);
    const int ar = find_row(4, ROW_SET, UI_SET_ADVANCED);
    CHECK(ar > 0 && !ui_row_visible(ui, &ui_tabs[4].rows[ar]) && !ui_menu_basic(ui), "without the toggle: no Advanced settings row, every row");
    CHECK(ui_get(ui, UI_SET_ADVANCED) == 0 && !strcmp(ui_setting_key(UI_SET_ADVANCED), "advanced_settings") && ui_setdesc[UI_SET_ADVANCED].def == 0 &&
          !ui_setdesc[UI_SET_ADVANCED].picture, "advanced_settings: OFF by default, not a picture setting");
    CHECK(ar > 0 && ui_tabs[4].rows[ar - 1].kind == ROW_ACTION && ui_tabs[4].rows[ar - 1].id == ACT_DIAG && ui_tabs[4].rows[ar + 1].kind == ROW_HEADER,
          "Advanced settings: the last SYSTEM row above INFO");
    char before[UI_NTABS][1024];
    for (int t = 0; t < UI_NTABS; t++) { shown(ui, t, before[t], sizeof before[t], 1); CHECK(ui_tab_visible(ui, t), "tab %d shown", t); }
    ui_free(ui);

    /* toggle on, Advanced OFF: the basic menu */
    ui = fresh(NULL, 1);
    CHECK(ui_menu_basic(ui), "the receiver's start: the basic menu");
    for (int t = 0; t < UI_NTABS; t++) {
        shown(ui, t, a, sizeof a, 1);
        CHECK(!strcmp(a, basic_rows[t]), "basic %s: %s (want %s)", ui_tabs[t].name, a, basic_rows[t]);
        shown(ui, t, a, sizeof a, 0);
        int n = 1; for (const char *p = a; *p; p++) n += *p == '|';
        CHECK(n >= 5 && n <= 9, "basic %s: %d rows (5 to 9)", ui_tabs[t].name, n);
        CHECK(ui_tab_visible(ui, t), "basic: tab %s shown", ui_tabs[t].name);
        for (int i = 0; i < ui_tabs[t].nrows; i++) {        /* hidden: the advanced rows and nothing else */
            const ui_row_t *r = &ui_tabs[t].rows[i];
            if (r->kind == ROW_HEADER) continue;
            ui->adv_toggle = 0;
            int legacy = ui_row_visible(ui, r) || (r->kind == ROW_SET && r->id == UI_SET_ADVANCED);
            ui->adv_toggle = 1;
            CHECK(ui_row_visible(ui, r) == (legacy && r->level == LV_BASIC), "basic %s > %s: shown only if basic", ui_tabs[t].name, r->label);
        }
    }
    /* Advanced ON: the menu before, the same rows in the same order, and the Advanced settings row */
    ui->val[UI_SET_ADVANCED] = 1;
    CHECK(!ui_menu_basic(ui), "Advanced ON: no longer the basic menu");
    for (int t = 0; t < UI_NTABS; t++) {
        shown(ui, t, a, sizeof a, 1);
        char *p = strstr(a, "|Advanced settings");
        if (p) memmove(p, p + strlen("|Advanced settings"), strlen(p + strlen("|Advanced settings")) + 1);
        CHECK(!strcmp(a, before[t]), "advanced %s is the menu before (+ Advanced settings): %s / %s", ui_tabs[t].name, a, before[t]);
        CHECK((t == 4) == (p != NULL), "the Advanced settings row on SYSTEM only");
    }
    /* the rows' own conditions still apply in the basic menu: Resolution and Refresh rate need the display-mode ops,
       Recordings the recording ops, OUTPUT stays with Display under it */
    ui->val[UI_SET_ADVANCED] = 0;
    ui->ops.out_modes = NULL; ui->ops.rec_count = NULL;
    shown(ui, 2, a, sizeof a, 1); shown(ui, 3, b, sizeof b, 1);
    CHECK(!strcmp(a, "[ON SCREEN]|Banner|Signal readout|Without signal|Display|Signal details"), "basic SIGNAL without display modes: %s", a);
    CHECK(!strcmp(b, "Record|Quality|When signal is lost|Space left|Recording mark"), "basic DVR without recordings: %s", b);
    ui->ops = ops_all;
    /* PAL locked: no Hue either way (an advanced row anyway); Level colour fix is advanced too */
    st.pal = 1; tick(ui);
    shown(ui, 1, a, sizeof a, 1);
    CHECK(!strcmp(a, basic_rows[1]), "basic PICTURE on PAL: %s", a);
    ui_free(ui);
}

/* a list of rows with no basic row: no row shows in the basic menu (a tab like that is left out of the tab bar) */
static void test_empty(void)
{
    static const ui_row_t only_adv[] = {
        { ROW_HEADER, 0, "TEST", NULL, LV_BASIC },
        { ROW_SET, UI_SET_GAMMA, "Gamma", "x", LV_ADV },
        { ROW_SET, UI_SET_TINT, "Tint", "x", LV_ADV },
    };
    ui_t *ui = fresh(NULL, 1);
    CHECK(!ui_rows_any(ui, only_adv, 3), "basic: a list of advanced rows has nothing to show");
    ui->val[UI_SET_ADVANCED] = 1;
    CHECK(ui_rows_any(ui, only_adv, 3), "advanced: it has");
    ui->val[UI_SET_ADVANCED] = 0;
    /* SIGNAL's RECEPTION section is all advanced: its header goes too; the INFO header stays (About under it) */
    for (int t = 0; t < UI_NTABS; t++)
        for (int i = 0; i < ui_tabs[t].nrows; i++) {
            const ui_row_t *r = &ui_tabs[t].rows[i];
            if (r->kind != ROW_HEADER) continue;
            int any = 0;
            for (int j = i + 1; j < ui_tabs[t].nrows && ui_tabs[t].rows[j].kind != ROW_HEADER; j++)
                any |= ui_row_visible(ui, &ui_tabs[t].rows[j]);
            CHECK(ui_row_visible(ui, r) == any, "basic: header %s shown only with a row under it", r->label);
            if (!strcmp(r->label, "RECEPTION")) CHECK(!ui_row_visible(ui, r), "RECEPTION hidden in the basic menu");
        }
    CHECK(ui_tab_visible(ui, 4) && !ui_tab_visible(ui, -1) && !ui_tab_visible(ui, UI_NTABS), "tab range");
    ui_free(ui);
}

/* ------------------------------------------------------------------ navigation */

static void test_navigation(void)
{
    char want[1024], got[1024];
    ui_t *ui = fresh(NULL, 1);
    open_menu(ui);
    CHECK(ui_screen(ui) == UI_SCREEN_MENU && ui->tab == 0, "menu open on CHANNEL");
    /* DOWN through every tab: the basic rows in order, then round to the first again; UP the other way */
    for (int t = 0; t < UI_NTABS; t++) {
        to_tab(ui, t);
        CHECK(ui->tab == t, "LEFT / RIGHT reach tab %d", t);
        shown(ui, t, want, sizeof want, 0);
        int first = ui->sel[t];
        got[0] = 0;
        for (int n = 0; n < 40; n++) {
            size_t l = strlen(got);
            snprintf(got + l, sizeof got - l, "%s%s", l ? "|" : "", cur(ui)->label);
            key(ui, UI_KEY_DOWN);
            if (ui->sel[t] == first) break;
        }
        CHECK(!strcmp(got, want), "DOWN on %s: %s (want %s)", ui_tabs[t].name, got, want);
        key(ui, UI_KEY_UP);
        const char *last = strrchr(want, '|');
        CHECK(!strcmp(cur(ui)->label, last ? last + 1 : want), "UP from the first row wraps to %s (%s)", last ? last + 1 : want, cur(ui)->label);
        key(ui, UI_KEY_DOWN);
    }
    /* random keys (no OK: no edits, no actions): the cursor is always on a row that shows */
    unsigned rs = 12345;
    int bad = 0;
    for (int n = 0; n < 4000; n++) {
        rs = rs * 1103515245u + 12345u;
        static const ui_key_t ks[4] = { UI_KEY_UP, UI_KEY_DOWN, UI_KEY_LEFT, UI_KEY_RIGHT };
        key(ui, ks[(rs >> 16) & 3]);
        if (n % 7 == 0) tick(ui);
        const ui_row_t *r = cur(ui);
        if (!ui_row_selectable(r) || !ui_row_visible(ui, r) || ui_screen(ui) != UI_SCREEN_MENU) bad++;
    }
    CHECK(bad == 0, "4000 random keys: the cursor never on a hidden row (%d)", bad);

    /* Advanced ON through the menu: OK, DOWN (OFF -> ON), OK; the rows show at once */
    ncalls = 0;
    menu_goto(ui, 4, ROW_SET, UI_SET_ADVANCED);
    CHECK(cur(ui)->id == UI_SET_ADVANCED && cur(ui)->kind == ROW_SET, "on SYSTEM > Advanced settings");
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK); tick(ui);
    CHECK(ui_get(ui, UI_SET_ADVANCED) == 1 && last_set(UI_SET_ADVANCED) == 1 && !ui_menu_basic(ui), "Advanced settings ON (reported once: %d)", count_set(UI_SET_ADVANCED));
    CHECK(cur(ui)->id == UI_SET_ADVANCED, "the cursor stays on the row");
    /* go to an advanced row (PICTURE > Gamma), then OFF again: PICTURE opens on a row that shows */
    menu_goto(ui, 1, ROW_SET, UI_SET_GAMMA);
    CHECK(cur(ui)->id == UI_SET_GAMMA, "on PICTURE > Gamma");
    menu_goto(ui, 4, ROW_SET, UI_SET_ADVANCED);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_UP); key(ui, UI_KEY_OK); tick(ui);
    CHECK(ui_get(ui, UI_SET_ADVANCED) == 0 && ui_menu_basic(ui), "Advanced settings OFF");
    key(ui, UI_KEY_LEFT); key(ui, UI_KEY_LEFT); key(ui, UI_KEY_LEFT);
    CHECK(ui->tab == 1 && ui_row_visible(ui, cur(ui)) && cur(ui)->level == LV_BASIC, "PICTURE: the cursor moved off Gamma to %s", cur(ui)->label);
    /* ESC while editing the toggle undoes it */
    menu_goto(ui, 4, ROW_SET, UI_SET_ADVANCED);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN);
    CHECK(ui_get(ui, UI_SET_ADVANCED) == 1, "stepping shows the rows live");
    key(ui, UI_KEY_ESC); tick(ui);
    CHECK(ui_get(ui, UI_SET_ADVANCED) == 0 && !ui->editing && ui_screen(ui) == UI_SCREEN_MENU, "ESC undoes it");
    ui_free(ui);
}

/* ------------------------------------------------------------------ hidden settings keep their values and effect */

static void test_values(const char *dir)
{
    char path[512];
    snprintf(path, sizeof path, "%s/adv_settings.txt", dir);
    remove(path);
    ui_t *ui = fresh(path, 1);
    open_menu(ui);
    /* set advanced rows while they show: Fade hold 0.25 s, Gamma 1.20, Narrow filter ALWAYS */
    ui->val[UI_SET_ADVANCED] = 1; tick(ui);
    menu_goto(ui, 2, ROW_SET, UI_SET_FADE_HOLD);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_UP); key(ui, UI_KEY_UP); key(ui, UI_KEY_OK);
    menu_goto(ui, 1, ROW_SET, UI_SET_GAMMA);
    key(ui, UI_KEY_OK); for (int i = 0; i < 4; i++) key(ui, UI_KEY_UP); key(ui, UI_KEY_OK);
    ui->val[UI_SET_NARROW] = 2;
    CHECK(ui_get(ui, UI_SET_FADE_HOLD) == 250 && ui_get(ui, UI_SET_GAMMA) == 120, "fade hold 0.25 s, gamma 1.20 (%d %d)", ui_get(ui, UI_SET_FADE_HOLD), ui_get(ui, UI_SET_GAMMA));
    /* Advanced OFF: they hide and keep their values; nothing is reported for them */
    menu_goto(ui, 4, ROW_SET, UI_SET_ADVANCED);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_UP); key(ui, UI_KEY_OK);
    ncalls = 0;
    CHECK(ui_get(ui, UI_SET_ADVANCED) == 0, "Advanced OFF");
    adv(ui, 3000);
    CHECK(ui_get(ui, UI_SET_FADE_HOLD) == 250 && ui_get(ui, UI_SET_GAMMA) == 120 && ui_get(ui, UI_SET_NARROW) == 2 &&
          count_set(UI_SET_FADE_HOLD) == 0 && count_set(UI_SET_GAMMA) == 0 && count_set(UI_SET_NARROW) == 0, "hidden: values kept, no setting calls");
    {
        FILE *f = fopen(path, "r");
        char buf[8192]; size_t n = f ? fread(buf, 1, sizeof buf - 1, f) : 0; buf[n] = 0;
        if (f) fclose(f);
        CHECK(strstr(buf, "settings_version: 10\n") && strstr(buf, "fade_hold_ms: 250\n") && strstr(buf, "gamma: 120\n") &&
              strstr(buf, "narrow_filter: 2\n") && strstr(buf, "advanced_settings: 0\n"), "the file keeps the hidden values, Advanced OFF");
    }
    ui_free(ui);
    /* a new start: the hidden values reach the receiver as before (one setting call each) */
    ui = fresh(path, 1);
    int seen = 0;
    for (int i = 0; i < ncalls; i++) seen += calls[i].kind == 'S' && ((calls[i].a == UI_SET_FADE_HOLD && calls[i].b == 250) ||
                                                                  (calls[i].a == UI_SET_GAMMA && calls[i].b == 120) || (calls[i].a == UI_SET_NARROW && calls[i].b == 2));
    CHECK(seen == 3 && ui_menu_basic(ui), "ui_new reports the hidden values (%d of 3), basic menu", seen);
    /* Reset picture in the basic menu resets the whole tab, hidden rows too (as before: the help says "every setting
       on this tab"); the slots stay */
    open_menu(ui);
    menu_goto(ui, 1, ROW_ACTION, ACT_RESET);
    CHECK(cur(ui)->id == ACT_RESET && cur(ui)->kind == ROW_ACTION, "on Reset picture");
    ncalls = 0;
    key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_GAMMA) == 100 && last_set(UI_SET_GAMMA) == 100 && ui_get(ui, UI_SET_FADE_HOLD) == 250,
          "Reset picture: gamma back to 1.00 (hidden), fade hold (not a picture row) kept");
    /* Goggle look in the basic menu sets its hidden rows too (colour fix, white level, gamma) */
    menu_goto(ui, 1, ROW_ACTION, ACT_GOGGLE);
    key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_LEVEL_FIX) == 1 && ui_get(ui, UI_SET_WHITE_LEVEL) == 110 && ui_get(ui, UI_SET_GAMMA) == 95, "Goggle look sets its hidden rows");
    ui_free(ui);
}

/* ------------------------------------------------------------------ the settings file */

static void test_file(const char *dir)
{
    char path[512];
    snprintf(path, sizeof path, "%s/adv_beta9.txt", dir);
    /* a beta9 file (version 9, no advanced_settings) with values away from the defaults */
    FILE *f = fopen(path, "w");
    if (f) {
        fputs("# AnalogAscention settings\nsettings_version: 9\nfrequency_mhz: 5843\nfine_tune: 2\nbrightness_levels: 7\ngamma: 115\n"
              "narrow_filter: 2\nfade_hold_ms: 500\nweak_assist: 0\ndiversity: 0\nsample_path: 0\nvsync_lock: 0\ndisplay: 2\n"
              "usb_video: 1\nlevel_colour_fix: 1\nslot2_used: 1\nslot2_gamma: 130\n", f);
        fclose(f);
    }
    int v[UI_SET_COUNT], d[UI_SET_COUNT];
    ui_slots_t sl; memset(&sl, 0, sizeof sl);
    set_defaults(v); set_defaults(d);
    CHECK(set_load(path, v, &sl) == 0, "beta9 file read");
    CHECK(v[UI_SET_ADVANCED] == 0 && v[UI_SET_FREQ_MHZ] == 5843 && v[UI_SET_FINE_TUNE] == 2 && v[UI_SET_BRIGHTNESS] == 7 && v[UI_SET_GAMMA] == 115 &&
          v[UI_SET_NARROW] == 2 && v[UI_SET_FADE_HOLD] == 500 && v[UI_SET_WEAK_ASSIST] == 0 && v[UI_SET_DIVERSITY] == 0 && v[UI_SET_SAMPLE_PATH] == 0 &&
          v[UI_SET_VSYNC_LOCK] == 0 && v[UI_SET_DISPLAY] == 2 && v[UI_SET_USB_VIDEO] == 1 && v[UI_SET_LEVEL_FIX] == 1 && sl.used[1] && sl.val[1][UI_SET_GAMMA] == 130,
          "beta9 file: Advanced OFF, every value kept");
    int other = 0;
    for (int i = 0; i < UI_SET_COUNT; i++)
        if (i != UI_SET_FREQ_MHZ && i != UI_SET_FINE_TUNE && i != UI_SET_BRIGHTNESS && i != UI_SET_GAMMA && i != UI_SET_NARROW && i != UI_SET_FADE_HOLD &&
            i != UI_SET_WEAK_ASSIST && i != UI_SET_DIVERSITY && i != UI_SET_SAMPLE_PATH && i != UI_SET_VSYNC_LOCK && i != UI_SET_DISPLAY &&
            i != UI_SET_USB_VIDEO && i != UI_SET_LEVEL_FIX) other += v[i] != d[i];
    CHECK(other == 0, "beta9 file: the rest at the defaults (%d differ)", other);
    /* the defaults of every setting: the values of 0.1.0-beta9, but Level colour fix ON (settings version 10) */
    static const struct { int id, def; } defs[] = {
        { UI_SET_FREQ_MHZ, 5740 }, { UI_SET_FINE_TUNE, UI_AUTO }, { UI_SET_SEARCH_BANDS, 0 }, { UI_SET_STANDARD, 0 }, { UI_SET_BRIGHTNESS, 0 },
        { UI_SET_CONTRAST, 100 }, { UI_SET_SATURATION, 100 }, { UI_SET_HUE, 0 }, { UI_SET_SHARPNESS, 2 }, { UI_SET_NOISE_REDUCTION, 1 },
        { UI_SET_COLOUR, 1 }, { UI_SET_ASPECT, 0 }, { UI_SET_MIRROR, 0 }, { UI_SET_FLIP, 0 }, { UI_SET_NEGATIVE, 0 }, { UI_SET_ANTENNA, 0 },
        { UI_SET_GAIN, UI_AUTO }, { UI_SET_BANNER, 1 }, { UI_SET_READOUT, 2 }, { UI_SET_NO_SIGNAL, 0 }, { UI_SET_DISPLAY, 0 },
        { UI_SET_DVR_QUALITY, 6 }, { UI_SET_DVR_ON_LOSS, 0 }, { UI_SET_STARTUP, 0 }, { UI_SET_LOOK, 0 }, { UI_SET_MENU_SIDE, 0 },
        { UI_SET_DEBUG_LOG, 0 }, { UI_SET_REC_MARK, 1 }, { UI_SET_OUT_W, 0 }, { UI_SET_OUT_H, 0 }, { UI_SET_OUT_MILLIHZ, 0 },
        { UI_SET_VSYNC_LOCK, 2 }, { UI_SET_BLACK_LEVEL, UI_AUTO }, { UI_SET_GAMMA, 100 }, { UI_SET_HIGHLIGHTS, 1 }, { UI_SET_PIC_SLOT, 1 },
        { UI_SET_WHITE_LEVEL, 100 }, { UI_SET_COLOUR_TEMP, 0 }, { UI_SET_TINT, 0 }, { UI_SET_LEVEL_FIX, 1 }, { UI_SET_FIELD_DISPLAY, 2 },
        { UI_SET_DIVERSITY, 2 }, { UI_SET_WEAK_ASSIST, 1 }, { UI_SET_FADE_HOLD, 1000 }, { UI_SET_RXLOG, 1 }, { UI_SET_NARROW, 1 },
        { UI_SET_SAMPLE_PATH, 1 }, { UI_SET_DMA_DETAIL, 0 }, { UI_SET_AUDIO, 0 }, { UI_SET_USB_VIDEO, 0 }, { UI_SET_ADVANCED, 0 } };
    int wrong = 0;
    for (unsigned i = 0; i < sizeof defs / sizeof defs[0]; i++) if (d[defs[i].id] != defs[i].def) { wrong++; printf("  default of %s: %d\n", ui_setdesc[defs[i].id].name, d[defs[i].id]); }
    CHECK(wrong == 0, "every default as in 0.1.0-beta9 but Level colour fix ON, Advanced settings OFF");
    /* a beta9 file's level_colour_fix: 0 (the default then, in every file) moves to ON; a version 10 file's OFF is kept */
    {
        FILE *g = fopen(path, "w"); if (g) { fputs("settings_version: 9\nlevel_colour_fix: 0\nslot1_used: 1\nslot1_level_colour_fix: 0\n", g); fclose(g); }
        int w[UI_SET_COUNT]; ui_slots_t s2; memset(&s2, 0, sizeof s2); set_defaults(w);
        for (int k = 0; k < UI_SLOTS; k++) for (int i = 0; i < UI_SET_COUNT; i++) s2.val[k][i] = w[i];
        CHECK(set_load(path, w, &s2) == 0 && w[UI_SET_LEVEL_FIX] == 1 && s2.val[0][UI_SET_LEVEL_FIX] == 1, "version 9 file, level_colour_fix 0: ON now (%d, slot %d)", w[UI_SET_LEVEL_FIX], s2.val[0][UI_SET_LEVEL_FIX]);
        g = fopen(path, "w"); if (g) { fputs("settings_version: 10\nlevel_colour_fix: 0\n", g); fclose(g); }
        set_defaults(w);
        CHECK(set_load(path, w, NULL) == 0 && w[UI_SET_LEVEL_FIX] == 0, "version 10 file, level_colour_fix 0: OFF kept (%d)", w[UI_SET_LEVEL_FIX]);
    }
    /* round trip: ON saved and read back; a value the row does not have is not taken */
    v[UI_SET_ADVANCED] = 1;
    snprintf(path, sizeof path, "%s/adv_roundtrip.txt", dir);
    int b[UI_SET_COUNT]; set_defaults(b);
    CHECK(set_save(path, v, &sl) == 0 && set_load(path, b, NULL) == 0 && b[UI_SET_ADVANCED] == 1 && b[UI_SET_FADE_HOLD] == 500 && !memcmp(b, v, sizeof b),
          "save and load: Advanced ON and every value back");
    CHECK(set_valid(UI_SET_ADVANCED, 0) && set_valid(UI_SET_ADVANCED, 1) && !set_valid(UI_SET_ADVANCED, 2), "OFF / ON only");
    f = fopen(path, "w");
    if (f) { fputs("settings_version: 9\nadvanced_settings: 7\n", f); fclose(f); }
    set_defaults(b);
    CHECK(set_load(path, b, NULL) == 0 && b[UI_SET_ADVANCED] == 0, "advanced_settings: 7 is ignored (OFF)");
    /* through the UI: a file with ON opens the advanced menu */
    f = fopen(path, "w");
    if (f) { fputs("settings_version: 9\nadvanced_settings: 1\n", f); fclose(f); }
    ui_t *ui = fresh(path, 1);
    CHECK(!ui_menu_basic(ui) && last_set(UI_SET_ADVANCED) == 1, "a file with ON: the advanced menu (reported at start)");
    ui_free(ui);
}

/* ------------------------------------------------------------------ renders */

static uint32_t *surf_px;
static unsigned char *rgb;
#define MAXRENDERS 64
static struct { char name[64]; uint64_t hash; } renders[MAXRENDERS];
static int nrenders;

static void fake_picture(int w, int h, int x, int y, unsigned char *p)    /* (as ui_test.c's) */
{
    int pw = h * 4 / 3, pl = (w - pw) / 2;
    if (x < pl || x >= pl + pw) { p[0] = p[1] = p[2] = 0; return; }
    float u = (float)(x - pl) / pw, v = (float)y / h;
    float horizon = 0.52f - 0.07f * u;
    int r, g, b;
    if (v < horizon) { r = 150; g = 166; b = 176; }
    else if (v < horizon + 0.12f) { r = 104; g = 120; b = 98; }
    else { r = 96; g = 116; b = 82; }
    p[0] = (unsigned char)r; p[1] = (unsigned char)g; p[2] = (unsigned char)b;
}
static uint64_t surface_hash(const uint32_t *px, int w, int h)
{
    uint64_t hsh = 1469598103934665603ull;
    for (size_t i = 0; i < (size_t)w * h; i++)
        for (int k = 0; k < 4; k++) { hsh ^= (px[i] >> (8 * k)) & 255; hsh *= 1099511628211ull; }
    return hsh;
}
static void save_png(const char *dir, ui_t *ui, int w, int h, const char *name)
{
    ui_surface_t s = { surf_px, w, h, w };
    ui_draw(ui, &s);
    if (nrenders < MAXRENDERS) {
        snprintf(renders[nrenders].name, sizeof renders[nrenders].name, "%dx%d_%s", w, h, name);
        renders[nrenders].hash = surface_hash(surf_px, w, h);
        nrenders++;
    }
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            unsigned char *p = rgb + ((size_t)y * w + x) * 3;
            fake_picture(w, h, x, y, p);
            uint32_t c = surf_px[(size_t)y * w + x];
            unsigned a = c >> 24;
            p[0] = (unsigned char)(((c >> 16) & 255) + p[0] * (255 - a) / 255);
            p[1] = (unsigned char)(((c >> 8) & 255) + p[1] * (255 - a) / 255);
            p[2] = (unsigned char)((c & 255) + p[2] * (255 - a) / 255);
        }
    char path[512];
    snprintf(path, sizeof path, "%s/%dx%d_%s.png", dir, w, h, name);
    if (!stbi_write_png(path, w, h, 3, rgb, w * 3)) { failures++; printf("FAIL cannot write %s\n", path); }
}

/* every tab of the basic menu (cursor on the first row), and of the advanced one with the cursor on the first, a
   middle and the last row (the long tabs scroll: the three show every row) */
static void test_renders(const char *dir)
{
    static const int sizes[][2] = { { 1280, 720 }, { 1920, 1080 } };
    char name[64];
    for (unsigned si = 0; si < sizeof sizes / sizeof sizes[0]; si++) {
        const int w = sizes[si][0], h = sizes[si][1];
        for (int t = 0; t < UI_NTABS; t++) {
            ui_t *ui = fresh(NULL, 1);
            open_menu(ui); to_tab(ui, t); tick(ui);
            snprintf(name, sizeof name, "basic_%d_%s", t + 1, ui_tabs[t].name);
            save_png(dir, ui, w, h, name);
            ui_free(ui);
        }
        for (int t = 0; t < UI_NTABS; t++)
            for (int part = 0; part < 3; part++) {
                if (si && part) continue;                           /* 1080p: the top of each tab */
                ui_t *ui = fresh(NULL, 1);
                ui->val[UI_SET_ADVANCED] = 1;
                open_menu(ui); to_tab(ui, t);
                int nvis = 0, last = 0;
                for (int i = 0; i < ui_tabs[t].nrows; i++) if (ui_row_selectable(&ui_tabs[t].rows[i]) && ui_row_visible(ui, &ui_tabs[t].rows[i])) { nvis++; last = i; }
                (void)last;
                const int steps = part == 0 ? 0 : part == 1 ? nvis / 2 : nvis - 1;
                for (int k = 0; k < steps; k++) key(ui, UI_KEY_DOWN);
                tick(ui);
                snprintf(name, sizeof name, "advanced_%d_%s_%c", t + 1, ui_tabs[t].name, "tmb"[part]);
                save_png(dir, ui, w, h, name);
                ui_free(ui);
            }
    }
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s OUTDIR [REFERENCE_HASHES]\n", argv[0]); return 2; }
    const char *dir = argv[1];
    surf_px = malloc((size_t)1920 * 1080 * 4);
    rgb = malloc((size_t)1920 * 1080 * 3);
    if (!surf_px || !rgb) return 2;
    printf("advanced settings: rows\n");       test_rows();
    printf("advanced settings: empty sections\n"); test_empty();
    printf("advanced settings: navigation\n"); test_navigation();
    printf("advanced settings: hidden values\n"); test_values(dir);
    printf("advanced settings: settings file\n"); test_file(dir);
    printf("advanced settings: renders\n");    test_renders(dir);
    char path[512];
    snprintf(path, sizeof path, "%s/adv_render_hashes.txt", dir);
    FILE *f = fopen(path, "w");
    for (int i = 0; f && i < nrenders; i++) fprintf(f, "%s %016llx\n", renders[i].name, (unsigned long long)renders[i].hash);
    if (f) fclose(f);
    if (argc > 2) {
        FILE *r = fopen(argv[2], "r");
        CHECK(r != NULL, "reference hashes %s missing", argv[2]);
        int total = 0, matched = 0;
        char nm[64]; unsigned long long hv;
        while (r && fscanf(r, "%63s %llx", nm, &hv) == 2) {
            total++;
            int found = 0;
            for (int i = 0; i < nrenders; i++)
                if (!strcmp(renders[i].name, nm)) { found = 1; CHECK(renders[i].hash == hv, "render %s differs from the reference", nm); matched += renders[i].hash == hv; }
            CHECK(found, "render %s missing", nm);
        }
        if (r) fclose(r);
        printf("  %d of %d renders pixel-identical to %s\n", matched, total, argv[2]);
        CHECK(total == nrenders, "reference has %d renders, this run %d", total, nrenders);
    }
    printf("%d checks, %d failed\n", checks, failures);
    free(surf_px); free(rgb);
    return failures ? 1 : 0;
}
