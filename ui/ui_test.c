// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
/* PC test for the AnalogAscention UI library.
 *   ui_test OUTDIR
 * (a) renders every screen at 1280x720 and 1920x1080 over a fake picture into PNG files in OUTDIR,
 * (b) runs scripted key sequences and checks the state machine and the ops calls,
 * (c) prints the time of a full ui_draw per screen and size.
 * Exit code 0 only if every check passes. */
#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE
#include "ui_internal.h"

#include <malloc.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "third_party/stb_image_write.h"
#include "font/font_data.h"     /* the built-in faces, used as "own" fonts in the theme test */
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

/* ------------------------------------------------------------------ fake receiver: records ops calls */

#define LOGN 4096
static struct { char kind; int a, b, c; } calls[LOGN];
static int ncalls;

static void op_tune(void *u, int khz) { (void)u; if (ncalls < LOGN) { calls[ncalls].kind = 'T'; calls[ncalls].a = khz; ncalls++; } }
static void op_set(void *u, int id, int v) { (void)u; if (ncalls < LOGN) { calls[ncalls].kind = 'S'; calls[ncalls].a = id; calls[ncalls].b = v; ncalls++; } }
static void op_act(void *u, int id) { (void)u; if (ncalls < LOGN) { calls[ncalls].kind = 'A'; calls[ncalls].a = id; ncalls++; } }
/* designated: a positional { tune, setting, action } still compiles, but -Wextra warns about the
 * recording callbacks it leaves out */
static const ui_ops_t ops = { .tune = op_tune, .setting = op_set, .action = op_act };

static int failures, checks;
#define CHECK(cond, ...) do { checks++; if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void clear_calls(void) { ncalls = 0; }
static int count(char kind) { int n = 0; for (int i = 0; i < ncalls; i++) n += calls[i].kind == kind; return n; }
static int last_tune(void) { for (int i = ncalls - 1; i >= 0; i--) if (calls[i].kind == 'T') return calls[i].a; return -1; }
static int has_action(int id) { for (int i = 0; i < ncalls; i++) if (calls[i].kind == 'A' && calls[i].a == id) return 1; return 0; }
static int last_set(int id) { for (int i = ncalls - 1; i >= 0; i--) if (calls[i].kind == 'S' && calls[i].a == id) return calls[i].b; return -1000; }
static int count_set(int id) { int n = 0; for (int i = 0; i < ncalls; i++) n += calls[i].kind == 'S' && calls[i].a == id; return n; }

/* ------------------------------------------------------------------ fake receiver state */

static ui_state_t st;
static unsigned T;      /* fake clock, ms */

static void st_default(void)
{
    memset(&st, 0, sizeof st);
    st.khz = 5740000;
    st.locked = 1;
    st.cn_db = 31;
    st.antenna = 1;
    st.pal = 0;
    st.dvr_free_mb = 12600;
    st.temp_c = 47;
    st.radio_image = "OPEN8030 analog 0.3";
    st.version = "0.1.0";
}

static void key(ui_t *ui, ui_key_t k) { ui_key(ui, k, T); }
static int tick(ui_t *ui) { return ui_tick(ui, &st, T); }
static void adv(ui_t *ui, unsigned ms) { unsigned end = T + ms; while (T < end) { T += 50; if (T > end) T = end; tick(ui); } }

/* a plausible search result: levels per channel and found list */
static void fake_search(int done, int finished)
{
    static const struct { int idx, lvl; } peaks[] = {
        { 1, 52 }, { 6, 30 }, { 8, 34 }, { 14, 48 }, { 19, 36 }, { 24, 88 }, { 34, 31 }, { 37, 64 } };
    st.searching = !finished;
    st.search_total = 88;
    st.search_done = done;
    st.search_khz = done < 88 ? ui_channel_khz(done / 8, done % 8) : 0;
    for (int i = 0; i < 96; i++) st.search_level[i] = (unsigned char)(6 + (i * 7) % 6);
    for (unsigned k = 0; k < sizeof peaks / sizeof peaks[0]; k++) st.search_level[peaks[k].idx] = (unsigned char)peaks[k].lvl;
    st.n_found = 0;
    if (done > 24) { st.found[st.n_found].khz = 5740000; st.found[st.n_found].cn_db = 31; st.found[st.n_found].pal = 0; st.found[st.n_found].has_picture = 1; st.n_found++; }
    if (done > 37) { st.found[st.n_found].khz = 5843000; st.found[st.n_found].cn_db = 22; st.found[st.n_found].pal = 0; st.found[st.n_found].has_picture = 1; st.n_found++; }
    if (done > 19) { st.found[st.n_found].khz = 5645000; st.found[st.n_found].cn_db = 14; st.found[st.n_found].pal = 0; st.found[st.n_found].has_picture = 0; st.n_found++; }
}

/* ------------------------------------------------------------------ rendering to PNG over a fake picture */

static uint32_t *surf_px;
static unsigned char *rgb;

static void fake_picture(int w, int h, int x, int y, unsigned char *p)
{
    int pw = h * 4 / 3, pl = (w - pw) / 2;
    if (x < pl || x >= pl + pw) { p[0] = p[1] = p[2] = 0; return; }
    float u = (float)(x - pl) / pw, v = (float)y / h;
    float horizon = 0.52f - 0.07f * u;
    int r, g, b;
    if (v < horizon) { r = 150; g = 166; b = 176; }          /* sky */
    else if (v < horizon + 0.12f) { r = 104; g = 120; b = 98; }
    else { r = 96; g = 116; b = 82; }                       /* field */
    /* two gates so that the transparency is visible */
    float gx[2] = { 0.25f, 0.62f }, gw[2] = { 0.16f, 0.09f }, gy0[2] = { 0.42f, 0.46f }, gy1[2] = { 0.66f, 0.6f };
    for (int i = 0; i < 2; i++) {
        float t = 0.012f;
        int in = v > gy0[i] && v < gy1[i] && ((u > gx[i] && u < gx[i] + t) || (u > gx[i] + gw[i] - t && u < gx[i] + gw[i]));
        in |= u > gx[i] && u < gx[i] + gw[i] && v > gy0[i] && v < gy0[i] + t * 1.3f;
        if (in) { r = 216; g = 100; b = 58; }
    }
    /* fine checker stripe at the top to show partial alpha */
    if (v < 0.035f && ((x / 8 + y / 8) & 1)) { r = 230; g = 230; b = 230; }
    p[0] = (unsigned char)r; p[1] = (unsigned char)g; p[2] = (unsigned char)b;
}

static double now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}

static double cold_ms;      /* time of the last first draw (empty glyph cache) */

/* FNV-1a over the UI surface (premultiplied ARGB, before compositing over the fake picture) */
static uint64_t surface_hash(const uint32_t *px, int w, int h)
{
    uint64_t hsh = 1469598103934665603ull;
    for (size_t i = 0; i < (size_t)w * h; i++) {
        uint32_t v = px[i];
        for (int k = 0; k < 4; k++) {
            hsh ^= (v >> (8 * k)) & 255;
            hsh *= 1099511628211ull;
        }
    }
    return hsh;
}

/* hashes of every render, written to OUTDIR/render_hashes.txt and compared with a reference file */
#define MAXRENDERS 128
static struct { char name[64]; uint64_t hash; } renders[MAXRENDERS];
static int nrenders;

static void save_png(const char *dir, ui_t *ui, int w, int h, const char *name)
{
    ui_surface_t s = { surf_px, w, h, w };
    double t0 = now_ms();
    ui_draw(ui, &s);
    cold_ms = now_ms() - t0;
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
            unsigned cr = (c >> 16) & 255, cg = (c >> 8) & 255, cb = c & 255;
            p[0] = (unsigned char)(cr + p[0] * (255 - a) / 255);
            p[1] = (unsigned char)(cg + p[1] * (255 - a) / 255);
            p[2] = (unsigned char)(cb + p[2] * (255 - a) / 255);
        }
    char path[512];
    snprintf(path, sizeof path, "%s/%dx%d_%s.png", dir, w, h, name);
    if (!stbi_write_png(path, w, h, 3, rgb, w * 3)) { failures++; printf("FAIL cannot write %s\n", path); }
}

/* ------------------------------------------------------------------ timing */


static void time_draw(ui_t *ui, int w, int h, const char *name)
{
    ui_surface_t s = { surf_px, w, h, w };
    ui_draw(ui, &s);                                    /* warm the glyph cache */
    struct mallinfo2 m0 = mallinfo2();
    int n = 40;
    double t0 = now_ms();
    for (int i = 0; i < n; i++) ui_draw(ui, &s);
    double dt = (now_ms() - t0) / n;
    struct mallinfo2 m1 = mallinfo2();
    printf("  draw %-26s %4dx%-4d %7.3f ms   (first draw, empty glyph cache: %6.2f ms)\n", name, w, h, dt, cold_ms);
    CHECK(m0.uordblks == m1.uordblks && m0.hblkhd == m1.hblkhd, "ui_draw allocated memory (%s %dx%d)", name, w, h);
}

/* ------------------------------------------------------------------ scenes (shared by PNG and timing) */

typedef void (*scene_fn)(ui_t *ui);

static ui_t *fresh(const char *path)
{
    st_default();
    T = 1000;
    clear_calls();
    ui_t *ui = ui_new(&ops, NULL, path);
    /* (the menus these tests step through and render are the standard path's: DMA, the default since settings
       version 8, adds PICTURE > DMA detail and SIGNAL > Audio; the tests for those set it themselves) */
    if (!path) ui->val[UI_SET_SAMPLE_PATH] = 0;
    tick(ui);
    return ui;
}

static void go_live(ui_t *ui) { adv(ui, 2100); }

/* in the channel panel: to button b of the row below the grid (0 AUTO SEARCH, 1 FREQUENCY, 2 MENU) */
static void to_button(ui_t *ui, int b)
{
    for (int i = 0; i < 12 && ui->pc_row != 11; i++) key(ui, UI_KEY_DOWN);
    while (ui->pc_btn > b) key(ui, UI_KEY_LEFT);
    while (ui->pc_btn < b) key(ui, UI_KEY_RIGHT);
}

static void sc_start(ui_t *ui) { adv(ui, 1300); }
static void sc_live_empty(ui_t *ui) { go_live(ui); adv(ui, 4100); }
static void sc_banner(ui_t *ui) { go_live(ui); st.recording = 1; st.rec_seconds = 134; key(ui, UI_KEY_ESC); tick(ui); }
static void sc_banner_pal(ui_t *ui) { go_live(ui); st.pal = 1; st.antenna = 0; st.cn_db = 12; key(ui, UI_KEY_ESC); tick(ui); }
static void sc_banner_manual(ui_t *ui) { go_live(ui); ui->val[UI_SET_FREQ_MHZ] = 5741; st.khz = 5741000; tick(ui); key(ui, UI_KEY_ESC); tick(ui); }
static void sc_nosig(ui_t *ui) { go_live(ui); st.recording = 1; st.rec_seconds = 137; st.locked = 0; st.cn_db = 4; adv(ui, 3200); }
static void fill_levels(ui_t *ui)
{
    static const int lv[][2] = { { 24, 78 }, { 8, 34 }, { 34, 30 }, { 6, 26 }, { 74, 34 } };
    for (unsigned i = 0; i < sizeof lv / sizeof lv[0]; i++) ui->levels[lv[i][0]] = (unsigned char)lv[i][1];
}
static void sc_channels(ui_t *ui)
{
    go_live(ui); fill_levels(ui);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_UP); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT); tick(ui);
}
static void sc_channels_rec(ui_t *ui) { st.recording = 1; st.rec_seconds = 75; sc_channels(ui); }
static void sc_channels_btn(ui_t *ui)
{
    go_live(ui); key(ui, UI_KEY_OK);
    to_button(ui, 1); tick(ui);
}
static void sc_channels_freq(ui_t *ui) { sc_channels_btn(ui); key(ui, UI_KEY_OK); key(ui, UI_KEY_UP); key(ui, UI_KEY_UP); tick(ui); }
static void sc_channels_nosig(ui_t *ui) { sc_channels(ui); st.locked = 0; adv(ui, 1200); }
static void open_menu(ui_t *ui)
{
    go_live(ui); key(ui, UI_KEY_OK);
    to_button(ui, 2); key(ui, UI_KEY_OK);
}
static void sc_menu_picture_edit(ui_t *ui)
{
    open_menu(ui); key(ui, UI_KEY_RIGHT);
    for (int i = 0; i < 14; i++) key(ui, UI_KEY_DOWN);     /* (Aspect, as in the design's picture) */
    key(ui, UI_KEY_OK); tick(ui);
}
/* the PICTURE tab's presets: Goggle look just set (its rows changed), then Brightness edited with a held key */
static void sc_menu_picture_goggle(ui_t *ui)
{
    open_menu(ui); key(ui, UI_KEY_RIGHT);
    for (int i = 0; i < 22; i++) key(ui, UI_KEY_DOWN);     /* (Goggle look) */
    key(ui, UI_KEY_OK); tick(ui);
}
static void sc_menu_picture_brightness(ui_t *ui)
{
    open_menu(ui); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_OK); key(ui, UI_KEY_UP);
    for (int i = 0; i < 8; i++) key(ui, (ui_key_t)(UI_KEY_UP | UI_KEY_REPEAT));    /* (+1 .. +6, then +10, +20, +30) */
    tick(ui);
}
static void sc_menu_channel(ui_t *ui) { st.recording = 1; st.rec_seconds = 42; open_menu(ui); tick(ui); }
static void sc_menu_channel_band_edit(ui_t *ui) { open_menu(ui); key(ui, UI_KEY_OK); tick(ui); }
static void menu_goto(ui_t *ui, int tab, int kind, int id);
static void sc_menu_signal(ui_t *ui)
{
    open_menu(ui); menu_goto(ui, 2, ROW_ACTION, ACT_DETAILS); key(ui, UI_KEY_OK);   /* (no longer the last row: RECEPTION follows) */
    adv(ui, 3000);
}
static void sc_menu_dvr(ui_t *ui) { open_menu(ui); for (int i = 0; i < 3; i++) key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_DOWN); tick(ui); }
static void sc_menu_system(ui_t *ui) { open_menu(ui); for (int i = 0; i < 4; i++) key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_OK); tick(ui); }
static void sc_menu_system_about(ui_t *ui) { open_menu(ui); for (int i = 0; i < 4; i++) key(ui, UI_KEY_RIGHT); for (int i = 0; i < 6; i++) key(ui, UI_KEY_UP); tick(ui); }
static void sc_menu_right(ui_t *ui)
{
    open_menu(ui); for (int i = 0; i < 4; i++) key(ui, UI_KEY_RIGHT);
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK); tick(ui);
    st.locked = 0; adv(ui, 1500);
}
static void sc_channels_right(ui_t *ui) { sc_menu_right(ui); st.locked = 1; key(ui, UI_KEY_ESC); adv(ui, 200); }
static void sc_search_running(ui_t *ui)
{
    go_live(ui); key(ui, UI_KEY_OK);
    to_button(ui, 0); key(ui, UI_KEY_OK);
    fake_search(64, 0); adv(ui, 200);
}
static void sc_search_done(ui_t *ui) { sc_search_running(ui); fake_search(88, 1); adv(ui, 200); key(ui, UI_KEY_DOWN); tick(ui); }
static void sc_search_nothing(ui_t *ui)
{
    sc_search_running(ui); st.n_found = 0; adv(ui, 100);
    st.searching = 0; st.search_done = 88; adv(ui, 200);
}

/* ------------------------------------------------------------------ fake recorder / player */

static ui_rec_info_t fake_recs[64];
static int fake_n, n_count_calls, n_info_calls;

static void fake_recs_make(int n)
{
    fake_n = n;
    for (int i = 0; i < n; i++) {
        long long t = 1795701792LL - i * 5400LL - (i * 37 % 60) * 60;   /* 26 NOV 2026 14:03, then older */
        ui_rec_info_t *r = &fake_recs[i];
        memset(r, 0, sizeof *r);
        snprintf(r->name, sizeof r->name, "AA_%02d%02d_%02d.mp4", 26 - i / 16, (int)(t / 3600 % 24), i);
        r->seconds = 20 + (i * 97) % 600;
        r->size_mb = r->seconds * 3 / 4;
        r->mtime = t;
    }
    n_count_calls = n_info_calls = 0;
}

static int op_rcount(void *u) { (void)u; n_count_calls++; return fake_n; }
static int op_rinfo(void *u, int i, ui_rec_info_t *o)
{
    (void)u;
    n_info_calls++;
    if (i < 0 || i >= fake_n) return -1;
    *o = fake_recs[i];
    return 0;
}
static int fake_play_fail;      /* rec_play returns this */
static int op_rplay(void *u, int i) { (void)u; if (ncalls < LOGN) { calls[ncalls].kind = 'P'; calls[ncalls].a = i; ncalls++; } return fake_play_fail; }
static void op_rdel(void *u, int i)
{
    (void)u;
    if (ncalls < LOGN) { calls[ncalls].kind = 'D'; calls[ncalls].a = i; ncalls++; }
    if (i >= 0 && i < fake_n) {
        memmove(&fake_recs[i], &fake_recs[i + 1], (size_t)(fake_n - i - 1) * sizeof fake_recs[0]);
        fake_n--;
    }
}
static void op_player(void *u, int cmd, int arg) { (void)u; if (ncalls < LOGN) { calls[ncalls].kind = 'Y'; calls[ncalls].a = cmd; calls[ncalls].b = arg; ncalls++; } }
static const ui_ops_t ops_rec = { .tune = op_tune, .setting = op_set, .action = op_act, .rec_count = op_rcount,
                                   .rec_info = op_rinfo, .rec_play = op_rplay, .rec_delete = op_rdel, .player = op_player };

static int count_kind_a(char kind, int a) { int n = 0; for (int i = 0; i < ncalls; i++) n += calls[i].kind == kind && calls[i].a == a; return n; }
static int last_player(int *arg)
{
    for (int i = ncalls - 1; i >= 0; i--)
        if (calls[i].kind == 'Y') { if (arg) *arg = calls[i].b; return calls[i].a; }
    return -1;
}

/* menu -> DVR tab -> Recordings row (with the recording callbacks present) */
static void open_dvr(ui_t *ui)
{
    ui->ops = ops_rec;
    open_menu(ui);
    for (int i = 0; i < 3; i++) key(ui, UI_KEY_RIGHT);
}
static void open_recordings(ui_t *ui) { open_dvr(ui); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK); }

static void sc_menu_dvr_rec(ui_t *ui) { fake_recs_make(12); open_dvr(ui); key(ui, UI_KEY_DOWN); tick(ui); }
static void sc_rec_list(ui_t *ui) { fake_recs_make(40); open_recordings(ui); for (int i = 0; i < 12; i++) key(ui, UI_KEY_DOWN); tick(ui); }
static void sc_rec_delete(ui_t *ui) { fake_recs_make(3); st.recording = 1; st.rec_seconds = 61; open_recordings(ui); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_REC); tick(ui); }
static void sc_rec_empty(ui_t *ui) { fake_recs_make(0); open_recordings(ui); tick(ui); }
static void sc_rec_nosignal(ui_t *ui) { fake_recs_make(3); open_recordings(ui); st.locked = 0; adv(ui, 2200); }
static void sc_player(ui_t *ui)
{
    fake_recs_make(3); open_recordings(ui); key(ui, UI_KEY_OK);
    st.playing = 1; st.play_seconds = 42; st.play_total_seconds = 134; st.locked = 0; adv(ui, 1000);
}
static void sc_player_paused(ui_t *ui) { sc_player(ui); key(ui, UI_KEY_OK); st.play_paused = 1; adv(ui, 6000); }
static void sc_player_clean(ui_t *ui) { sc_player(ui); adv(ui, 4100); }
static void sc_live_rec_mark(ui_t *ui) { go_live(ui); st.recording = 1; st.rec_seconds = 754; adv(ui, 4200); }
static void sc_live_rec_mark_nosig(ui_t *ui)
{
    go_live(ui); ui->val[UI_SET_BANNER] = 0;
    st.recording = 1; st.rec_seconds = 3725; st.locked = 0; adv(ui, 4300);
}
static void sc_live_heat(ui_t *ui) { go_live(ui); st.temp_c = 76; st.cpu_cap_mhz = 1416; adv(ui, 4200); }
static void sc_channels_open(ui_t *ui) { go_live(ui); fill_levels(ui); key(ui, UI_KEY_OK); tick(ui); }

/* ------------------------------------------------------------------ fake display (modes) */

static ui_out_mode_t fake_modes[UI_OUT_MAX_MODES];
static int fake_nmodes, n_omodes_calls, fake_apply_fail;

static void fake_display(int which)
{
    static const ui_out_mode_t tv[] = {
        { 1280, 720, 50000 }, { 1280, 720, 60000 }, { 1920, 1080, 50000 }, { 1920, 1080, 59940 }, { 1920, 1080, 60000 },
        { 1920, 1080, 100000 }, { 1920, 1080, 120000 }, { 2560, 1440, 60000 }, { 2560, 1440, 120000 },
        { 3840, 2160, 30000 }, { 3840, 2160, 60000 }, { 1920, 1080, 60000 } /* duplicate on purpose */ };
    static const ui_out_mode_t mon[] = { { 1920, 1080, 60000 }, { 1280, 720, 60000 }, { 1280, 720, 50000 } };
    const ui_out_mode_t *src = which ? mon : tv;
    fake_nmodes = which ? (int)(sizeof mon / sizeof mon[0]) : (int)(sizeof tv / sizeof tv[0]);
    memcpy(fake_modes, src, (size_t)fake_nmodes * sizeof *src);
}
static int op_omodes(void *u, ui_out_mode_t *l, int max)
{
    (void)u;
    n_omodes_calls++;
    int n = fake_nmodes < max ? fake_nmodes : max;
    memcpy(l, fake_modes, (size_t)n * sizeof *l);
    return n;
}
static int op_oapply(void *u, int w, int h, int m)
{
    (void)u;
    if (ncalls < LOGN) { calls[ncalls].kind = 'O'; calls[ncalls].a = w; calls[ncalls].b = h; calls[ncalls].c = m; ncalls++; }
    return fake_apply_fail;
}
/* SIGNAL > HDMI test: the receiver's modes for the screen, best first */
static ui_out_mode_t fake_cand[4] = { { 1920, 1080, 120000 }, { 1920, 1080, 59940 }, { 1280, 720, 60000 } };
static int fake_ncand = 3, n_cand_calls;
static int op_ocand(void *u, ui_out_mode_t *l, int max)
{
    (void)u;
    n_cand_calls++;
    int n = fake_ncand < max ? fake_ncand : max;
    memcpy(l, fake_cand, (size_t)n * sizeof *l);
    return n;
}
static const ui_ops_t ops_out = { .tune = op_tune, .setting = op_set, .action = op_act,
                                  .out_modes = op_omodes, .out_apply = op_oapply, .out_candidates = op_ocand };
static const ui_ops_t ops_out_nocand = { .tune = op_tune, .setting = op_set, .action = op_act,
                                         .out_modes = op_omodes, .out_apply = op_oapply };

static int last_apply(int *w, int *h, int *m)
{
    for (int i = ncalls - 1; i >= 0; i--)
        if (calls[i].kind == 'O') { *w = calls[i].a; *h = calls[i].b; *m = calls[i].c; return 1; }
    return 0;
}

/* to row (kind, id) of a menu tab */
static void menu_goto(ui_t *ui, int tab, int kind, int id)
{
    while (ui->tab > tab) key(ui, UI_KEY_LEFT);
    while (ui->tab < tab) key(ui, UI_KEY_RIGHT);
    for (int i = 0; i < 24; i++) {
        const ui_row_t *r = &ui_tabs[tab].rows[ui->sel[tab]];
        if (r->kind == kind && r->id == id) return;
        key(ui, UI_KEY_DOWN);
    }
}

static void out_setup(ui_t *ui)
{
    fake_display(0);
    ui->ops = ops_out;
    st.out_w = 1920; st.out_h = 1080; st.out_millihz = 59940;
    st.can_vsync_lock = 1;
    st.display_hint = "LOWEST DELAY needs the screen at the camera's rate (59.94 Hz).";
}
static void sc_menu_output(ui_t *ui) { out_setup(ui); open_menu(ui); menu_goto(ui, 2, ROW_RES, UI_SET_OUT_W); tick(ui); }
static void sc_menu_res_edit(ui_t *ui) { sc_menu_output(ui); key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN); tick(ui); }
static void sc_menu_vsync(ui_t *ui) { out_setup(ui); open_menu(ui); menu_goto(ui, 2, ROW_SET, UI_SET_VSYNC_LOCK); tick(ui); }
static void sc_menu_hdmi_test(ui_t *ui)          /* SIGNAL > HDMI test: the second mode on trial, 7 s left */
{
    out_setup(ui); open_menu(ui); menu_goto(ui, 2, ROW_ACTION, ACT_HDMI_TEST); key(ui, UI_KEY_OK); adv(ui, 10000); adv(ui, 3000);
}
static void sc_menu_system_screen(ui_t *ui)      /* SYSTEM > Screen: the name from the EDID, why this mode in the help line */
{
    st.screen_name = "XREAL Air";
    st.screen_why = "AUTO 1920x1080 120 Hz: listed by the screen, fixed rates only. Refresh Sync off (AUTO: fixed rates).";
    open_menu(ui); menu_goto(ui, 4, ROW_INFO, INFO_SCREEN); tick(ui);
}
static void sc_menu_diag_saved(ui_t *ui)
{
    st.can_diag = 1; open_menu(ui); menu_goto(ui, 4, ROW_ACTION, ACT_DIAG);
    st.diag = 3; st.diag_msg = "AnalogAscention_diag_20261129_075348.zip"; tick(ui);
}
static void sc_menu_dma_antenna(ui_t *ui)        /* sample path DMA: one antenna in the stream, said under the row */
{
    st.can_force_antenna = 1; st.antenna_hint = "DMA: AUTO stays on antenna A; B uses the narrow filter";
    open_menu(ui); menu_goto(ui, 2, ROW_SET, UI_SET_ANTENNA); tick(ui);
}
static void sc_menu_dma_detail(ui_t *ui)         /* sample path DMA: PICTURE > DMA detail shown under Sharpness, CRISP picked */
{
    ui->val[UI_SET_SAMPLE_PATH] = 1;
    open_menu(ui); menu_goto(ui, 1, ROW_SET, UI_SET_DMA_DETAIL); key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN); tick(ui);
}
static void sc_display_confirm(ui_t *ui) { sc_menu_res_edit(ui); key(ui, UI_KEY_OK); adv(ui, 3200); }
static void sc_details_output(ui_t *ui)
{
    out_setup(ui); st.display_hint = NULL; open_menu(ui);
    menu_goto(ui, 2, ROW_ACTION, ACT_DETAILS); key(ui, UI_KEY_OK); adv(ui, 2000);
}
static void sc_rec_cannot_play(ui_t *ui)
{
    fake_recs_make(3); open_recordings(ui); key(ui, UI_KEY_DOWN);
    fake_play_fail = 1; key(ui, UI_KEY_OK); fake_play_fail = 0; tick(ui);
}

static const struct { const char *name; scene_fn fn; } scenes[] = {
    { "01_start", sc_start },
    { "02_live_empty", sc_live_empty },
    { "03_live_banner_rec", sc_banner },
    { "04_live_banner_pal_weak", sc_banner_pal },
    { "05_live_banner_manual", sc_banner_manual },
    { "06_live_nosignal_rec", sc_nosig },
    { "07_channels", sc_channels },
    { "08_channels_rec", sc_channels_rec },
    { "09_channels_buttons", sc_channels_btn },
    { "10_channels_freq_edit", sc_channels_freq },
    { "11_channels_nosignal", sc_channels_nosig },
    { "12_menu_picture_edit", sc_menu_picture_edit },
    { "12b_menu_picture_goggle", sc_menu_picture_goggle },
    { "12c_menu_picture_brightness_held", sc_menu_picture_brightness },
    { "13_menu_channel_rec", sc_menu_channel },
    { "14_menu_band_edit", sc_menu_channel_band_edit },
    { "15_menu_signal_details", sc_menu_signal },
    { "16_menu_dvr", sc_menu_dvr },
    { "17_menu_system_hd_armed", sc_menu_system },
    { "18_menu_system_about", sc_menu_system_about },
    { "19_menu_right_nosignal", sc_menu_right },
    { "20_channels_right", sc_channels_right },
    { "21_search_running", sc_search_running },
    { "22_search_done", sc_search_done },
    { "23_search_nothing", sc_search_nothing },
    { "24_menu_dvr_recordings", sc_menu_dvr_rec },
    { "25_recordings_scrolled", sc_rec_list },
    { "26_recordings_delete_rec", sc_rec_delete },
    { "27_recordings_empty", sc_rec_empty },
    { "28_recordings_nosignal", sc_rec_nosignal },
    { "29_player_bar_nosignal", sc_player },
    { "30_player_paused", sc_player_paused },
    { "31_player_clean", sc_player_clean },
    { "32_live_rec_mark", sc_live_rec_mark },
    { "33_live_rec_mark_nosignal_banner_off", sc_live_rec_mark_nosig },
    { "34_recordings_cannot_play", sc_rec_cannot_play },
    { "35_channels_just_opened", sc_channels_open },
    { "36_menu_output_rows", sc_menu_output },
    { "37_menu_resolution_edit", sc_menu_res_edit },
    { "38_display_confirm", sc_display_confirm },
    { "39_signal_details_output", sc_details_output },
    { "40_menu_refresh_sync_help", sc_menu_vsync },
    { "41_menu_system_diag_saved", sc_menu_diag_saved },
    { "42_menu_signal_dma_antenna", sc_menu_dma_antenna },
    { "43_menu_picture_dma_detail", sc_menu_dma_detail },
    { "44_live_heat_throttled", sc_live_heat },
    { "45_menu_hdmi_test", sc_menu_hdmi_test },
    { "46_menu_system_screen", sc_menu_system_screen },
};
#define NSCENES (int)(sizeof scenes / sizeof scenes[0])

/* ------------------------------------------------------------------ scripted checks */

static void test_behaviour(const char *dir)
{
    char path[512];
    snprintf(path, sizeof path, "%s/test_settings.txt", dir);
    unlink(path);

    /* ui_new: one setting call per saved setting (not FREQ/BAND/CHANNEL), one tune */
    st_default();
    T = 1000;
    clear_calls();
    ui_t *ui = ui_new(&ops, NULL, path);
    CHECK(ui_get(ui, UI_SET_SAMPLE_PATH) == 1, "sample path DMA by default (no settings file)");
    ui->val[UI_SET_SAMPLE_PATH] = 0;                  /* (the steps below count the standard path's menu rows) */
    int nsaved = 0;
    for (int i = 0; i < UI_SET_COUNT; i++) nsaved += ui_setting_key(i) && i != UI_SET_FREQ_MHZ && i != UI_SET_BAND && i != UI_SET_CHANNEL &&
                                                i != UI_SET_OUT_W && i != UI_SET_OUT_H && i != UI_SET_OUT_MILLIHZ;
    CHECK(count('S') == nsaved, "ui_new setting calls %d, want %d", count('S'), nsaved);
    CHECK(count('T') == 1 && last_tune() == 5740000, "ui_new tune calls %d (%d)", count('T'), last_tune());
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 0 && ui_get(ui, UI_SET_CONTRAST) == 100 && ui_get(ui, UI_SET_SATURATION) == 100 &&
          ui_get(ui, UI_SET_GAMMA) == 100 && ui_get(ui, UI_SET_HIGHLIGHTS) == 1 && ui_get(ui, UI_SET_PIC_SLOT) == 1 && ui_get(ui, UI_SET_BLACK_LEVEL) == UI_AUTO &&
          ui_get(ui, UI_SET_WHITE_LEVEL) == 100 && ui_get(ui, UI_SET_COLOUR_TEMP) == 0 && ui_get(ui, UI_SET_TINT) == 0 && ui_get(ui, UI_SET_LEVEL_FIX) == 1 &&
          ui_get(ui, UI_SET_FINE_TUNE) == UI_AUTO && ui_get(ui, UI_SET_DVR_QUALITY) == 6, "defaults");

    /* start screen for 2 s */
    tick(ui);
    CHECK(ui_screen(ui) == UI_SCREEN_START, "start screen first");
    adv(ui, 1900);
    CHECK(ui_screen(ui) == UI_SCREEN_START, "start screen at 1.9 s");
    adv(ui, 200);
    CHECK(ui_screen(ui) == UI_SCREEN_LIVE, "live after 2 s");

    /* arrows do nothing in live view */
    adv(ui, 5000);
    clear_calls();
    key(ui, UI_KEY_UP); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_LEFT); key(ui, UI_KEY_RIGHT);
    tick(ui);
    CHECK(ncalls == 0 && ui_screen(ui) == UI_SCREEN_LIVE, "arrows in live view: %d calls, screen %d", ncalls, ui_screen(ui));

    /* ESC shows the banner for 4 s; tick return values */
    adv(ui, 5000);
    ui_surface_t s = { surf_px, 1280, 720, 1280 };
    ui_draw(ui, &s);
    CHECK(!ui->v.banner, "banner hidden before ESC");
    CHECK(tick(ui) == 0, "tick without change returns 0");
    st.cn_db = 20; st.rec_seconds = 99;
    adv(ui, 300);
    CHECK(tick(ui) == 0, "hidden values do not cause redraws");
    key(ui, UI_KEY_ESC);
    CHECK(tick(ui) == 1 && ui->v.banner, "ESC shows the banner");
    ui_draw(ui, &s);
    adv(ui, 3900);
    CHECK(ui->v.banner, "banner still up at 3.9 s");
    adv(ui, 200);
    CHECK(!ui->v.banner, "banner gone after 4 s");
    CHECK(tick(ui) == 1, "banner hiding needs a redraw");
    ui_draw(ui, &s);

    /* REC in live view */
    clear_calls();
    key(ui, UI_KEY_REC);
    CHECK(has_action(UI_ACT_RECORD_TOGGLE) && count('A') == 1, "REC in live view");

    /* channel panel: opens on the FREQUENCY button (harmless), UP enters the grid on the tuned
     * channel; OK on a cell tunes and the panel stays */
    clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(ui_screen(ui) == UI_SCREEN_CHANNELS && ui->pc_row == 11 && ui->pc_btn == 1, "panel opens on FREQUENCY (row %d btn %d)", ui->pc_row, ui->pc_btn);
    key(ui, UI_KEY_LEFT); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_LEFT);
    CHECK(ncalls == 0 && ui->pc_row == 11 && ui->pc_btn == 1, "arrows along the buttons change nothing");
    key(ui, UI_KEY_UP);
    CHECK(ui->pc_row == 3 && ui->pc_col == 0, "UP enters the grid on F1 (row %d col %d)", ui->pc_row, ui->pc_col);
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT);
    CHECK(ncalls == 0, "moving the cursor does not tune");
    key(ui, UI_KEY_OK);
    CHECK(count('T') == 1 && last_tune() == 5732000, "OK on R3 tunes 5732000 (got %d)", last_tune());
    CHECK(ui_screen(ui) == UI_SCREEN_CHANNELS, "panel stays open after tuning");
    CHECK(ui_get(ui, UI_SET_FREQ_MHZ) == 5732 && ui_get(ui, UI_SET_BAND) == 4 && ui_get(ui, UI_SET_CHANNEL) == 2, "R3 setting");
    st.khz = 5732000; tick(ui);
    /* duplicate frequency: R7 = F8 = 5880 keeps R */
    clear_calls();
    for (int i = 0; i < 4; i++) key(ui, UI_KEY_RIGHT);
    key(ui, UI_KEY_OK);
    CHECK(last_tune() == 5880000 && ui_get(ui, UI_SET_BAND) == 4 && ui_get(ui, UI_SET_CHANNEL) == 6, "R7 stays R7 (band %d ch %d)", ui_get(ui, UI_SET_BAND), ui_get(ui, UI_SET_CHANNEL));
    st.khz = 5880000; tick(ui);
    /* REC in the panel */
    clear_calls();
    key(ui, UI_KEY_REC);
    CHECK(has_action(UI_ACT_RECORD_TOGGLE), "REC in channel panel");
    /* LEFT/RIGHT clamp at the row ends */
    for (int i = 0; i < 10; i++) key(ui, UI_KEY_RIGHT);
    CHECK(ui->pc_col == 7, "RIGHT stops at channel 8");
    /* buttons below the grid; FREQUENCY editor */
    key(ui, UI_KEY_UP); key(ui, UI_KEY_UP); key(ui, UI_KEY_UP); key(ui, UI_KEY_UP); key(ui, UI_KEY_UP);
    CHECK(ui->pc_row == 11 && ui->pc_btn == 2, "UP from the top row reaches the buttons (row %d btn %d)", ui->pc_row, ui->pc_btn);
    key(ui, UI_KEY_LEFT);
    clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(ui->freq_edit && ui->freq_edit_mhz == 5880, "OK on FREQUENCY edits");
    key(ui, UI_KEY_UP); key(ui, UI_KEY_UP); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_DOWN);
    CHECK(ncalls == 0 && ui->freq_edit_mhz == 5891, "frequency steps without tuning (%d)", ui->freq_edit_mhz);
    key(ui, UI_KEY_ESC);
    CHECK(!ui->freq_edit && ncalls == 0 && ui_screen(ui) == UI_SCREEN_CHANNELS, "ESC leaves the editor without tuning");
    key(ui, UI_KEY_OK); key(ui, UI_KEY_LEFT); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(last_tune() == 5869000 && !ui->freq_edit && ui_get(ui, UI_SET_BAND) == -1, "OK tunes 5869 MHz (got %d)", last_tune());
    st.khz = 5869000; tick(ui);
    /* back to F1 for the rest */
    key(ui, UI_KEY_DOWN);
    CHECK(ui->pc_row == 0, "DOWN from the buttons wraps to band A");
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN);
    for (int i = 0; i < 8; i++) key(ui, UI_KEY_LEFT);
    key(ui, UI_KEY_OK);
    CHECK(last_tune() == 5740000, "back on F1");
    st.khz = 5740000; tick(ui);
    key(ui, UI_KEY_ESC);
    CHECK(ui_screen(ui) == UI_SCREEN_LIVE, "ESC closes the panel");

    /* menu */
    key(ui, UI_KEY_OK);
    CHECK(ui->pc_row == 11 && ui->pc_btn == 1, "reopened on FREQUENCY (btn %d)", ui->pc_btn);
    key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_OK);
    CHECK(ui_screen(ui) == UI_SCREEN_MENU && ui->tab == 0, "MENU button opens the menu");
    clear_calls();
    key(ui, UI_KEY_REC);
    CHECK(has_action(UI_ACT_RECORD_TOGGLE), "REC in menu");
    for (int i = 0; i < 10; i++) key(ui, UI_KEY_LEFT);
    CHECK(ui->tab == 0, "LEFT stops at the first tab");
    for (int i = 0; i < 10; i++) key(ui, UI_KEY_RIGHT);
    CHECK(ui->tab == 4, "RIGHT stops at the last tab");
    for (int i = 0; i < 3; i++) key(ui, UI_KEY_LEFT);
    CHECK(ui->tab == 1 && ui->sel[1] == 0, "PICTURE tab, Brightness");
    /* edit, step live (1 level a step, LEFT / RIGHT 10 to the next multiple of 10), ESC restores */
    clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(ui->editing, "OK edits");
    key(ui, UI_KEY_UP); key(ui, UI_KEY_UP); key(ui, UI_KEY_UP);
    CHECK(count_set(UI_SET_BRIGHTNESS) == 3 && last_set(UI_SET_BRIGHTNESS) == 3 && ui_get(ui, UI_SET_BRIGHTNESS) == 3, "brightness steps live by 1 to +3");
    key(ui, UI_KEY_RIGHT);
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 10, "RIGHT: +3 -> +10");
    for (int i = 0; i < 12; i++) key(ui, UI_KEY_RIGHT);
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 100, "brightness stops at +100");
    key(ui, UI_KEY_LEFT);
    CHECK(ui->tab == 1 && ui->editing && ui_get(ui, UI_SET_BRIGHTNESS) == 90, "LEFT while editing: 10 down, the tab stays");
    key(ui, UI_KEY_ESC);
    CHECK(!ui->editing && last_set(UI_SET_BRIGHTNESS) == 0 && ui_get(ui, UI_SET_BRIGHTNESS) == 0, "ESC restores brightness 0");
    /* a held UP: single steps, then (after KEY_FAST_AFTER repeats) the big step */
    key(ui, UI_KEY_OK); key(ui, UI_KEY_UP);
    for (int i = 0; i < KEY_FAST_AFTER; i++) key(ui, (ui_key_t)(UI_KEY_UP | UI_KEY_REPEAT));
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 1 + KEY_FAST_AFTER, "held UP: steps of 1 first (%d)", ui_get(ui, UI_SET_BRIGHTNESS));
    key(ui, (ui_key_t)(UI_KEY_UP | UI_KEY_REPEAT));
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 10, "then 10 (%d)", ui_get(ui, UI_SET_BRIGHTNESS));
    key(ui, (ui_key_t)(UI_KEY_UP | UI_KEY_REPEAT));
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 20, "and on by 10");
    key(ui, UI_KEY_UP);
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 21, "a new press: 1 again");
    key(ui, UI_KEY_ESC);
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 0, "ESC restores 0");
    key(ui, UI_KEY_ESC);
    CHECK(ui_screen(ui) == UI_SCREEN_CHANNELS, "ESC in the menu goes back to the channel panel");
    key(ui, UI_KEY_OK);       /* cursor is still on MENU */
    CHECK(ui_screen(ui) == UI_SCREEN_MENU && ui->tab == 1, "menu reopens on the same tab");
    key(ui, UI_KEY_OK); for (int i = 0; i < 5; i++) key(ui, UI_KEY_UP); key(ui, UI_KEY_OK);
    CHECK(!ui->editing && ui_get(ui, UI_SET_BRIGHTNESS) == 5, "OK keeps +5");
    /* contrast and saturation in % (steps of 5, 25 with LEFT / RIGHT) */
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN);
    CHECK(ui_get(ui, UI_SET_CONTRAST) == 95 && last_set(UI_SET_CONTRAST) == 95, "contrast 100 -> 95 %%");
    for (int i = 0; i < 9; i++) key(ui, UI_KEY_LEFT);
    CHECK(ui_get(ui, UI_SET_CONTRAST) == 0, "contrast stops at 0 %%");
    for (int i = 0; i < 20; i++) key(ui, UI_KEY_RIGHT);
    CHECK(ui_get(ui, UI_SET_CONTRAST) == 300, "contrast stops at 300 %%");
    key(ui, UI_KEY_ESC);
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    for (int i = 0; i < 25; i++) key(ui, UI_KEY_DOWN);
    CHECK(ui_get(ui, UI_SET_SATURATION) == 0 && last_set(UI_SET_SATURATION) == 0, "saturation down to 0 %% (black and white)");
    for (int i = 0; i < 20; i++) key(ui, UI_KEY_RIGHT);
    CHECK(ui_get(ui, UI_SET_SATURATION) == 400, "saturation up to 400 %%");
    key(ui, UI_KEY_ESC);
    CHECK(ui_get(ui, UI_SET_SATURATION) == 100 && ui_get(ui, UI_SET_CONTRAST) == 100, "ESC restores 100 %%");
    /* hue all the way round */
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    for (int i = 0; i < 15; i++) key(ui, UI_KEY_LEFT);
    CHECK(ui_get(ui, UI_SET_HUE) == -180, "hue down to -180");
    key(ui, UI_KEY_ESC);
    /* gamma in hundredths, shown as 1.00 */
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN);
    {
        char b[32]; set_label(UI_SET_GAMMA, ui_get(ui, UI_SET_GAMMA), b, sizeof b);
        CHECK(ui_get(ui, UI_SET_GAMMA) == 95 && !strcmp(b, "0.95"), "gamma 1.00 -> 0.95 (%s)", b);
        for (int i = 0; i < 20; i++) key(ui, UI_KEY_LEFT);
        CHECK(ui_get(ui, UI_SET_GAMMA) == 30, "gamma stops at 0.30");
    }
    key(ui, UI_KEY_ESC);
    /* black level: AUTO below -5.0 IRE, then 0.5 IRE steps (2.5 with LEFT / RIGHT) up to 20 IRE */
    key(ui, UI_KEY_DOWN);
    CHECK(ui->sel[1] == 5 && ui_tabs[1].rows[5].id == UI_SET_BLACK_LEVEL, "on Black level (%d)", ui->sel[1]);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN);
    CHECK(ui_get(ui, UI_SET_BLACK_LEVEL) == UI_AUTO, "black level: AUTO is the bottom");
    key(ui, UI_KEY_UP);
    CHECK(ui_get(ui, UI_SET_BLACK_LEVEL) == -50 && last_set(UI_SET_BLACK_LEVEL) == -50, "UP from AUTO is -5.0 IRE");
    key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT);
    {
        char b[32]; set_label(UI_SET_BLACK_LEVEL, ui_get(ui, UI_SET_BLACK_LEVEL), b, sizeof b);
        CHECK(ui_get(ui, UI_SET_BLACK_LEVEL) == 75 && !strcmp(b, "7.5 IRE"), "then 7.5 IRE (%s)", b);
    }
    key(ui, UI_KEY_UP);
    CHECK(ui_get(ui, UI_SET_BLACK_LEVEL) == 80, "8.0 IRE");
    key(ui, UI_KEY_ESC);
    CHECK(ui_get(ui, UI_SET_BLACK_LEVEL) == UI_AUTO, "ESC restores AUTO");
    /* white level, IRE */
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK); key(ui, UI_KEY_RIGHT);
    CHECK(ui->sel[1] == 6 && ui_get(ui, UI_SET_WHITE_LEVEL) == 110 && last_set(UI_SET_WHITE_LEVEL) == 110, "white level 100 -> 110 IRE");
    key(ui, UI_KEY_ESC);
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN);
    CHECK(ui->sel[1] == 7 && ui_get(ui, UI_SET_HIGHLIGHTS) == 2 && last_set(UI_SET_HIGHLIGHTS) == 2, "highlights: DOWN from ROLL OFF is STRONG");
    key(ui, UI_KEY_ESC);
    /* white balance: colour temperature and tint, -50 .. +50 */
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK); key(ui, UI_KEY_LEFT); key(ui, UI_KEY_OK);
    CHECK(ui->sel[1] == 8 && ui_get(ui, UI_SET_COLOUR_TEMP) == -10, "colour temp -10");
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK); for (int i = 0; i < 8; i++) key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_OK);
    CHECK(ui->sel[1] == 9 && ui_get(ui, UI_SET_TINT) == 50, "tint stops at +50");
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK); key(ui, UI_KEY_UP); key(ui, UI_KEY_OK);
    CHECK(ui->sel[1] == 10 && ui_get(ui, UI_SET_LEVEL_FIX) == 0 && last_set(UI_SET_LEVEL_FIX) == 0, "level colour fix OFF (from its default ON)");
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK); key(ui, UI_KEY_UP); key(ui, UI_KEY_UP);
    {
        char b[32]; set_label(UI_SET_SHARPNESS, ui_get(ui, UI_SET_SHARPNESS), b, sizeof b);
        CHECK(ui->sel[1] == 11 && ui_get(ui, UI_SET_SHARPNESS) == 0 && !strcmp(b, "OFF"), "sharpness: UP goes to OFF (%s)", b);
        for (int i = 0; i < 7; i++) key(ui, UI_KEY_DOWN);
        set_label(UI_SET_SHARPNESS, ui_get(ui, UI_SET_SHARPNESS), b, sizeof b);
        CHECK(ui_get(ui, UI_SET_SHARPNESS) == 7 && !strcmp(b, "PEAK 4"), "DOWN goes to PEAK 4 (%s)", b);
    }
    key(ui, UI_KEY_ESC);
    for (int i = 0; i < 11; i++) key(ui, UI_KEY_UP);
    CHECK(ui->sel[1] == 0, "back on Brightness (%d)", ui->sel[1]);
    /* headers and hidden rows (DMA detail, after Sharpness) are skipped, rows wrap */
    for (int i = 0; i < 13; i++) key(ui, UI_KEY_DOWN);
    CHECK(ui->sel[1] == 14, "on Colour (%d)", ui->sel[1]);
    key(ui, UI_KEY_DOWN);
    CHECK(ui->sel[1] == 16, "header skipped: on Aspect (%d)", ui->sel[1]);
    key(ui, UI_KEY_UP);
    CHECK(ui->sel[1] == 14, "header skipped going up (%d)", ui->sel[1]);
    for (int i = 0; i < 13; i++) key(ui, UI_KEY_UP);
    CHECK(ui->sel[1] == 0, "first row");
    key(ui, UI_KEY_UP);
    CHECK(ui->sel[1] == ui_tabs[1].nrows - 1, "UP wraps to the last row");
    key(ui, UI_KEY_DOWN);
    CHECK(ui->sel[1] == 0, "DOWN wraps to the first row");
    /* aspect: list order 4:3, 16:9, ZOOM; UP = the value drawn above */
    for (int i = 0; i < 14; i++) key(ui, UI_KEY_DOWN);
    key(ui, UI_KEY_OK);
    key(ui, UI_KEY_UP);
    CHECK(ui_get(ui, UI_SET_ASPECT) == 2, "UP from 4:3 is ZOOM");
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN);
    CHECK(ui_get(ui, UI_SET_ASPECT) == 1, "DOWN twice is 16:9");
    key(ui, UI_KEY_OK);
    /* presets: slot 2 gets the picture (brightness +5), loading it gives it back, an empty slot says so */
    /* field display: STEADY (the default: woven, the newest field alone where it moves), STEADY OSD (both fields on
       the same rows), STEADY PICTURE (bob) */
    for (int i = 0; i < 4; i++) key(ui, UI_KEY_DOWN);
    CHECK(ui_tabs[1].rows[ui->sel[1]].id == UI_SET_FIELD_DISPLAY, "on Field display (%d)", ui->sel[1]);
    CHECK(ui_get(ui, UI_SET_FIELD_DISPLAY) == 2, "field display: STEADY by default (%d)", ui_get(ui, UI_SET_FIELD_DISPLAY));
    clear_calls();
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_FIELD_DISPLAY) == 0 && last_set(UI_SET_FIELD_DISPLAY) == 0, "field display: STEADY OSD");
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_FIELD_DISPLAY) == 1 && last_set(UI_SET_FIELD_DISPLAY) == 1, "field display: STEADY PICTURE");
    key(ui, UI_KEY_DOWN);
    CHECK(ui_tabs[1].rows[ui->sel[1]].id == UI_SET_PIC_SLOT, "header skipped: on Preset slot (%d)", ui->sel[1]);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_PIC_SLOT) == 2, "slot 2");
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(ui->slots.used[1] && ui->slots.val[1][UI_SET_BRIGHTNESS] == 5 && ui->slots.val[1][UI_SET_SATURATION] == 100 && ui->slot_msg == 1,
          "Save to slot 2");
    for (int i = 0; i < 20; i++) key(ui, UI_KEY_UP);          /* (Save, Preset slot, Field display ... Aspect, Colour ... Brightness) */
    CHECK(ui->sel[1] == 0, "back on Brightness (%d)", ui->sel[1]);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_LEFT); key(ui, UI_KEY_LEFT); key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == -10, "brightness changed to -10");
    for (int i = 0; i < 21; i++) key(ui, UI_KEY_DOWN);
    CHECK(ui_tabs[1].rows[ui->sel[1]].id == ACT_SLOT_LOAD && ui_tabs[1].rows[ui->sel[1]].kind == ROW_ACTION, "on Load slot (%d)", ui->sel[1]);
    clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 5 && last_set(UI_SET_BRIGHTNESS) == 5 && count('S') == 1 && ui->slot_msg == 2, "Load slot 2 gives +5 back (one setting call)");
    key(ui, UI_KEY_UP); key(ui, UI_KEY_UP);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_PIC_SLOT) == 3, "slot 3");
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(ui->slot_msg == 3 && ui_get(ui, UI_SET_BRIGHTNESS) == 5, "slot 3 is empty: nothing changes");
    /* the goggle look: the picture rows set to it in one OK (the screen rows left alone) */
    clear_calls();
    key(ui, UI_KEY_DOWN);
    CHECK(ui_tabs[1].rows[ui->sel[1]].kind == ROW_ACTION && ui_tabs[1].rows[ui->sel[1]].id == ACT_GOGGLE, "on Goggle look");
    key(ui, UI_KEY_OK);
    CHECK(has_action(UI_ACT_GOGGLE_LOOK) && ui->slot_msg == 4 && ui_get(ui, UI_SET_BRIGHTNESS) == 0 && ui_get(ui, UI_SET_SATURATION) == 115 &&
          ui_get(ui, UI_SET_GAMMA) == 95 && ui_get(ui, UI_SET_WHITE_LEVEL) == 110 && ui_get(ui, UI_SET_LEVEL_FIX) == 1 && ui_get(ui, UI_SET_SHARPNESS) == 3 &&
          ui_get(ui, UI_SET_TINT) == 0 && ui_get(ui, UI_SET_COLOUR_TEMP) == 0 && last_set(UI_SET_SATURATION) == 115 && ui_get(ui, UI_SET_ASPECT) == 1 &&
          ui_get(ui, UI_SET_FIELD_DISPLAY) == 1,
          "goggle look set");
    /* reset picture (the slots stay) */
    clear_calls();
    key(ui, UI_KEY_DOWN);
    CHECK(ui_tabs[1].rows[ui->sel[1]].kind == ROW_ACTION && ui_tabs[1].rows[ui->sel[1]].id == ACT_RESET, "on Reset picture");
    key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 0 && ui_get(ui, UI_SET_ASPECT) == 0 && has_action(UI_ACT_RESET_PICTURE) && ui_get(ui, UI_SET_LEVEL_FIX) == 1 &&
          ui_get(ui, UI_SET_SATURATION) == 100 && ui_get(ui, UI_SET_WHITE_LEVEL) == 100 && ui_get(ui, UI_SET_GAMMA) == 100 &&
          ui_get(ui, UI_SET_FIELD_DISPLAY) == 2 && last_set(UI_SET_FIELD_DISPLAY) == 2 &&
          last_set(UI_SET_SATURATION) == 100 && last_set(UI_SET_ASPECT) == 0 && ui->slots.used[1] && ui_get(ui, UI_SET_PIC_SLOT) == 3, "reset picture, slots kept");
    key(ui, UI_KEY_LEFT);
    /* numeric with AUTO: fine tune */
    for (int i = 0; i < 3; i++) key(ui, UI_KEY_DOWN);
    key(ui, UI_KEY_OK);
    key(ui, UI_KEY_DOWN);
    CHECK(ui_get(ui, UI_SET_FINE_TUNE) == UI_AUTO, "fine tune stays AUTO at the bottom");
    key(ui, UI_KEY_UP);
    CHECK(ui_get(ui, UI_SET_FINE_TUNE) == -3, "UP from AUTO is -3");
    key(ui, UI_KEY_ESC);
    CHECK(ui_get(ui, UI_SET_FINE_TUNE) == UI_AUTO, "ESC restores AUTO");
    /* frequency row: live tune, LEFT/RIGHT 10 MHz, ESC retunes the old one */
    key(ui, UI_KEY_UP);
    clear_calls();
    key(ui, UI_KEY_OK); key(ui, UI_KEY_UP); key(ui, UI_KEY_RIGHT);
    CHECK(last_tune() == 5751000 && count('T') == 2, "frequency row tunes live (%d)", last_tune());
    key(ui, UI_KEY_ESC);
    CHECK(last_tune() == 5740000 && ui_get(ui, UI_SET_BAND) == 3 && ui_get(ui, UI_SET_CHANNEL) == 0, "ESC retunes F1");
    /* band row keeps the channel number */
    key(ui, UI_KEY_UP); key(ui, UI_KEY_UP);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN);
    CHECK(last_tune() == 5658000 && ui_get(ui, UI_SET_BAND) == 4, "band F -> R keeps channel 1 (%d)", last_tune());
    key(ui, UI_KEY_OK);
    st.khz = 5658000; tick(ui);
    /* Back to HD needs two OKs within 5 s */
    for (int i = 0; i < 4; i++) key(ui, UI_KEY_RIGHT);
    CHECK(ui->tab == 4 && ui->sel[4] == 0, "SYSTEM, Back to HD");
    clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(count('A') == 0 && ui->hd_armed, "first OK only asks");
    key(ui, UI_KEY_OK);
    CHECK(has_action(UI_ACT_BACK_TO_HD), "second OK switches");
    clear_calls();
    key(ui, UI_KEY_OK);
    adv(ui, 5100);
    CHECK(!ui->hd_armed, "the question times out after 5 s");
    key(ui, UI_KEY_OK);
    CHECK(count('A') == 0, "OK after the timeout asks again");
    key(ui, UI_KEY_ESC);
    CHECK(!ui->hd_armed && ui_screen(ui) == UI_SCREEN_MENU, "ESC cancels the question");
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_UP); key(ui, UI_KEY_OK);
    CHECK(count('A') == 0, "moving away cancels the question");
    key(ui, UI_KEY_ESC);
    key(ui, UI_KEY_ESC); key(ui, UI_KEY_ESC);
    CHECK(ui_screen(ui) == UI_SCREEN_LIVE, "ESC ESC ESC back to live");

    /* settings file: written 2 s after the last change, then reloaded */
    clear_calls();
    key(ui, UI_KEY_OK);
    for (int i = 0; i < 12 && ui->pc_row != 11; i++) key(ui, UI_KEY_DOWN);
    key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_OK);
    CHECK(ui_screen(ui) == UI_SCREEN_MENU && ui->tab == 4, "menu reopens on SYSTEM");
    for (int i = 0; i < 3; i++) key(ui, UI_KEY_LEFT);
    CHECK(ui->tab == 1 && ui->sel[1] == 0, "PICTURE reopens on Brightness, not on Reset picture");
    key(ui, UI_KEY_OK); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 10, "brightness +10");
    unlink(path);
    adv(ui, 1500);
    CHECK(access(path, F_OK) != 0, "not written before 2 s");
    adv(ui, 700);
    CHECK(access(path, F_OK) == 0, "written after 2 s");
    {
        FILE *f = fopen(path, "r");
        char buf[4096] = { 0 };
        size_t n = f ? fread(buf, 1, sizeof buf - 1, f) : 0;
        if (f) fclose(f);
        CHECK(n > 0 && strstr(buf, "brightness_levels: 10\n") && strstr(buf, "settings_version: 10\n") && strstr(buf, "sample_path: 0\n") && strstr(buf, "field_display: 2\n") && strstr(buf, "slot2_used: 1\n") &&
              strstr(buf, "slot2_brightness_levels: 5\n") && !strstr(buf, "slot3_used") && !strstr(buf, "slot1_used") &&
              strstr(buf, "frequency_mhz: 5658\n"), "file content");
    }
    ui_free(ui);
    clear_calls();
    ui = ui_new(&ops, NULL, path);
    CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 10 && ui_get(ui, UI_SET_FREQ_MHZ) == 5658 && last_tune() == 5658000 &&
          last_set(UI_SET_BRIGHTNESS) == 10 && ui->slots.used[1] && !ui->slots.used[0] && ui->slots.val[1][UI_SET_BRIGHTNESS] == 5 &&
          ui->slots.val[1][UI_SET_CONTRAST] == 100, "settings and slot 2 reloaded");
    ui_free(ui);

    /* a settings file of version 0.1.0: its picture adjustments (0..100 for the display hardware, against 0.1.0's
       look) are left out, the picture starts at STANDARD; everything else is taken over */
    {
        FILE *f = fopen(path, "w");
        if (f) { fputs("# AnalogAscention settings\nfrequency_mhz: 5800\nbrightness: 70\ncontrast: 60\nsaturation: 80\nhue: 12\naspect: 2\n", f); fclose(f); }
        clear_calls();
        ui = ui_new(&ops, NULL, path);
        CHECK(ui_get(ui, UI_SET_FREQ_MHZ) == 5800 && ui_get(ui, UI_SET_ASPECT) == 2 &&
              ui_get(ui, UI_SET_BRIGHTNESS) == 0 && ui_get(ui, UI_SET_CONTRAST) == 100 && ui_get(ui, UI_SET_SATURATION) == 100 &&
              ui_get(ui, UI_SET_HUE) == 0 && ui_get(ui, UI_SET_BLACK_LEVEL) == UI_AUTO, "0.1.0 file: picture at the standard decode, the rest kept");
        ui_free(ui);
    }
    /* a settings file of version 2 (the first colour rework): its adjustments converted to this version's units and steps */
    {
        FILE *f = fopen(path, "w");
        if (f) { fputs("# AnalogAscention settings\nsettings_version: 2\npic_brightness: 12\npic_contrast: -20\npic_saturation: 15\npic_hue: 7\npicture_mode: 1\nblack_level: 0\n", f); fclose(f); }
        ui = ui_new(&ops, NULL, path);
        CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == 12 && ui_get(ui, UI_SET_CONTRAST) == 80 && ui_get(ui, UI_SET_SATURATION) == 130 &&
              ui_get(ui, UI_SET_HUE) == 7 && ui_get(ui, UI_SET_BLACK_LEVEL) == 0, "version 2 file converted (%d %d %d %d)", ui_get(ui, UI_SET_BRIGHTNESS),
              ui_get(ui, UI_SET_CONTRAST), ui_get(ui, UI_SET_SATURATION), ui_get(ui, UI_SET_HUE));
        ui_free(ui);
    }
    /* a settings file of version 3 (0.1.0-beta3): taken over, gamma (-5..+5) and the Black level's AUTO (-1) converted,
       in the slots too; a version 4 file keeps its numbers as they are */
    {
        FILE *f = fopen(path, "w");
        if (f) { fputs("# AnalogAscention settings\nsettings_version: 3\nbrightness_levels: -25\ncontrast_pct: 140\ngamma: 3\nblack_level: -1\n"
                       "slot1_used: 1\nslot1_gamma: -5\nslot1_black_level: 75\nslot1_brightness_levels: 30\n", f); fclose(f); }
        ui = ui_new(&ops, NULL, path);
        CHECK(ui_get(ui, UI_SET_BRIGHTNESS) == -25 && ui_get(ui, UI_SET_CONTRAST) == 140 && ui_get(ui, UI_SET_GAMMA) == 125 &&
              ui_get(ui, UI_SET_BLACK_LEVEL) == UI_AUTO && ui->slots.used[0] && ui->slots.val[0][UI_SET_GAMMA] == 70 &&
              ui->slots.val[0][UI_SET_BLACK_LEVEL] == 75 && ui->slots.val[0][UI_SET_BRIGHTNESS] == 30 && ui->slots.val[0][UI_SET_WHITE_LEVEL] == 100,
              "version 3 file converted (gamma %d, black %d; slot gamma %d)", ui_get(ui, UI_SET_GAMMA), ui_get(ui, UI_SET_BLACK_LEVEL), ui->slots.val[0][UI_SET_GAMMA]);
        ui_free(ui);
        f = fopen(path, "w");
        if (f) { fputs("# AnalogAscention settings\nsettings_version: 4\ngamma: 140\nblack_level: -5\nwhite_level_ire: 120\n", f); fclose(f); }
        ui = ui_new(&ops, NULL, path);
        CHECK(ui_get(ui, UI_SET_GAMMA) == 140 && ui_get(ui, UI_SET_BLACK_LEVEL) == -5 && ui_get(ui, UI_SET_WHITE_LEVEL) == 120, "version 4 file as it is");
        ui_free(ui);
        /* version 4 wrote field_display 0 (STEADY OSD, its default) into every file: left out, STEADY; version 5's kept */
        f = fopen(path, "w");
        if (f) { fputs("# AnalogAscention settings\nsettings_version: 4\nfield_display: 0\naspect: 1\n", f); fclose(f); }
        ui = ui_new(&ops, NULL, path);
        CHECK(ui_get(ui, UI_SET_FIELD_DISPLAY) == 2 && ui_get(ui, UI_SET_ASPECT) == 1, "version 4 file: Field display at STEADY (%d)", ui_get(ui, UI_SET_FIELD_DISPLAY));
        ui_free(ui);
        f = fopen(path, "w");
        if (f) { fputs("# AnalogAscention settings\nsettings_version: 5\nfield_display: 1\n", f); fclose(f); }
        ui = ui_new(&ops, NULL, path);
        CHECK(ui_get(ui, UI_SET_FIELD_DISPLAY) == 1, "version 5 file: Field display kept (%d)", ui_get(ui, UI_SET_FIELD_DISPLAY));
        ui_free(ui);
    }
    /* the Hue row: NTSC only (with a PAL picture locked it is hidden) */
    {
        ui = fresh(NULL); go_live(ui);
        const ui_row_t *hr = NULL;
        for (int i = 0; i < ui_tabs[1].nrows; i++) if (ui_tabs[1].rows[i].kind == ROW_SET && ui_tabs[1].rows[i].id == UI_SET_HUE) hr = &ui_tabs[1].rows[i];
        const ui_row_t *lr = NULL;
        for (int i = 0; i < ui_tabs[1].nrows; i++) if (ui_tabs[1].rows[i].kind == ROW_SET && ui_tabs[1].rows[i].id == UI_SET_LEVEL_FIX) lr = &ui_tabs[1].rows[i];
        CHECK(hr && ui_row_visible(ui, hr) && lr && ui_row_visible(ui, lr), "Hue and Level colour fix rows shown with NTSC");
        st.pal = 1; adv(ui, 200);
        CHECK(hr && !ui_row_visible(ui, hr) && ui_row_visible(ui, lr), "Hue row hidden with a PAL picture, Level colour fix shown (PAL's too)");
        st.pal = 0; adv(ui, 200);
        ui_free(ui);
    }

    /* NO SIGNAL after 0.5 s, also in the menu, not on the search screen; lock back shows the banner */
    ui = fresh(NULL);
    go_live(ui);
    adv(ui, 5000);
    st.locked = 0;
    adv(ui, 400);
    CHECK(!ui->v.nosig, "no marker before 0.5 s");
    adv(ui, 200);
    CHECK(ui->v.nosig && ui->v.banner, "marker and banner after 0.5 s");
    adv(ui, 2500);
    CHECK(ui->v.nosig_secs == 3, "seconds since the loss (%d)", ui->v.nosig_secs);
    key(ui, UI_KEY_OK);
    CHECK(ui->v.nosig, "marker over the channel panel");
    st.locked = 1;
    tick(ui);
    CHECK(!ui->v.nosig, "marker gone with the lock");
    key(ui, UI_KEY_ESC);
    CHECK(ui->v.banner, "banner after the lock came back");
    ui_free(ui);

    /* Banner OFF: no banner on a channel change, ESC still shows it; ALWAYS */
    ui = fresh(NULL);
    go_live(ui);
    ui->val[UI_SET_BANNER] = 0;
    adv(ui, 5000);
    st.khz = 5760000; tick(ui);
    CHECK(!ui->v.banner, "banner off: no banner on a channel change");
    key(ui, UI_KEY_ESC);
    CHECK(ui->v.banner, "banner off: ESC still shows it");
    ui->val[UI_SET_BANNER] = 2;
    adv(ui, 10000);
    CHECK(ui->v.banner, "banner always");
    ui->val[UI_SET_BANNER] = 1;
    adv(ui, 5000);
    st.khz = 5780000; tick(ui);
    CHECK(ui->v.banner, "brief: banner on a channel change");
    CHECK(ui->v.khz == 5780000, "receiver's channel shown (%d)", ui->v.khz);
    adv(ui, 5000);
    st.khz = 5740000; adv(ui, 5000);
    st.khz = 5741300; tick(ui);       /* AUTO fine tune drift near the asked 5740 */
    CHECK(!ui->v.banner && ui->v.khz == 5740000, "fine tune drift shows F1 without a banner (%d)", ui->v.khz);
    ui_free(ui);

    /* search: cancel */
    ui = fresh(NULL);
    go_live(ui);
    key(ui, UI_KEY_OK); to_button(ui, 0);
    clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(has_action(UI_ACT_SEARCH_START) && ui_screen(ui) == UI_SCREEN_SEARCH, "AUTO SEARCH starts the search");
    CHECK(!ui_picture_visible(ui), "no picture while searching");
    fake_search(30, 0); st.khz = 5800000; st.locked = 0; adv(ui, 1000);
    CHECK(!ui->v.nosig, "no NO SIGNAL marker on the search screen");
    clear_calls();
    key(ui, UI_KEY_REC); key(ui, UI_KEY_LEFT); key(ui, UI_KEY_RIGHT);
    CHECK(ncalls == 0 && ui_screen(ui) == UI_SCREEN_SEARCH, "REC and LEFT/RIGHT do nothing in search");
    key(ui, UI_KEY_ESC);
    CHECK(has_action(UI_ACT_SEARCH_CANCEL) && last_tune() == 5740000 && ui_screen(ui) == UI_SCREEN_LIVE, "ESC cancels and returns to F1");
    st.searching = 0; st.locked = 1; st.khz = 5740000; tick(ui);
    for (int i = 0; i < 88; i++) if (ui->levels[i] != st.search_level[i] && i < 30) { CHECK(0, "levels kept for the panel"); break; }
    ui_free(ui);

    /* search: results, the list stays after the end, pick the second */
    ui = fresh(NULL);
    go_live(ui);
    key(ui, UI_KEY_OK); to_button(ui, 0);
    key(ui, UI_KEY_OK);
    fake_search(50, 0); adv(ui, 300);
    fake_search(88, 1); adv(ui, 3000);
    CHECK(ui_screen(ui) == UI_SCREEN_SEARCH && ui->s_phase == SP_LIST, "list stays after the search");
    clear_calls();
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_UP);
    key(ui, UI_KEY_OK);
    CHECK(last_tune() == 5843000 && ui_screen(ui) == UI_SCREEN_LIVE && !has_action(UI_ACT_SEARCH_CANCEL), "OK watches R6 (%d)", last_tune());
    CHECK(ui_get(ui, UI_SET_FREQ_MHZ) == 5843 && ui_get(ui, UI_SET_BAND) == 4 && ui_get(ui, UI_SET_CHANNEL) == 5, "R6 saved");
    ui_free(ui);

    /* search: OK while still running cancels first */
    ui = fresh(NULL);
    go_live(ui);
    key(ui, UI_KEY_OK); to_button(ui, 0);
    key(ui, UI_KEY_OK);
    fake_search(40, 0); adv(ui, 300);
    clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(has_action(UI_ACT_SEARCH_CANCEL) && last_tune() == 5740000 && ui_screen(ui) == UI_SCREEN_LIVE, "OK during the search");
    ui_free(ui);

    /* search: nothing with a picture -> back to the old channel after 3 s */
    ui = fresh(NULL);
    go_live(ui);
    key(ui, UI_KEY_OK); to_button(ui, 0);
    key(ui, UI_KEY_OK);
    fake_search(10, 0); st.n_found = 0; adv(ui, 300);
    st.searching = 0; st.search_done = 88;
    clear_calls();
    adv(ui, 2000);
    CHECK(ui_screen(ui) == UI_SCREEN_SEARCH && ui->s_phase == SP_NOTHING && count('T') == 0, "nothing found message");
    adv(ui, 1100);
    CHECK(ui_screen(ui) == UI_SCREEN_LIVE && last_tune() == 5740000, "back to F1 after nothing found");
    ui_free(ui);

    /* any key ends the start screen; REC works there */
    ui = fresh(NULL);
    clear_calls();
    key(ui, UI_KEY_REC);
    CHECK(ui_screen(ui) == UI_SCREEN_LIVE && has_action(UI_ACT_RECORD_TOGGLE), "REC on the start screen");
    ui_free(ui);

    /* channel table */
    int b, c;
    CHECK(ui_channel_khz(3, 0) == 5740000 && ui_channel_khz(10, 7) == 5200000 && ui_channel_khz(11, 0) == 0, "channel table");
    CHECK(ui_channel_find(5732400, &b, &c) && b == 4 && c == 2, "find R3");
    CHECK(!ui_channel_find(5741000, &b, &c), "5741 is not a channel");
    CHECK(!strcmp(ui_band_name(0), "BOSCAM A") && !strcmp(ui_band_name(10), "EXT X"), "band names");
    unlink(path);
}

/* ------------------------------------------------------------------ recordings and player */

/* follow-ups: rec_play failures, the REC banner and mark, ESC with Banner OFF */
static void test_display(const char *dir)
{
    int w, h, m;
    char path[512];
    snprintf(path, sizeof path, "%s/test_display_settings.txt", dir);
    unlink(path);

    /* no ops: rows hidden, nothing called */
    ui_t *ui = fresh(NULL);
    {
        int vis = 0;
        for (int i = 0; i < ui_tabs[2].nrows; i++)
            vis += (ui_tabs[2].rows[i].kind == ROW_RES || ui_tabs[2].rows[i].kind == ROW_RATE) && ui_row_visible(ui, &ui_tabs[2].rows[i]);
        CHECK(vis == 0, "Resolution / Refresh rate hidden without out_modes / out_apply");
    }
    ui_free(ui);

    /* first tick reads the list once and puts the stored (AUTO) mode on */
    st_default(); T = 1000; clear_calls();
    fake_display(0); n_omodes_calls = 0; fake_apply_fail = 0;
    ui = ui_new(&ops_out, NULL, path);
    st.out_w = 1920; st.out_h = 1080; st.out_millihz = 59940;
    tick(ui);
    CHECK(n_omodes_calls == 1 && last_apply(&w, &h, &m) && w == 0 && h == 0 && m == 0, "first tick: list read, AUTO applied");
    clear_calls();
    adv(ui, 3000);
    CHECK(n_omodes_calls == 1 && count('O') == 0, "no re-reads or applies per tick");
    {
        int rw[8], rh[8], r[16];
        int n = out_res_list(ui, rw, rh);
        CHECK(n == 4 && rw[0] == 3840 && rw[1] == 2560 && rw[2] == 1920 && rw[3] == 1280, "resolutions largest first, no duplicates (%d)", n);
        n = out_rate_list(ui, 1920, 1080, r);
        CHECK(n == 5 && r[0] == 50000 && r[1] == 59940 && r[4] == 120000, "rates ascending, no duplicates (%d)", n);
        char b[32];
        out_rate_label(59940, b, sizeof b);
        CHECK(!strcmp(b, "59.94 Hz"), "59.94 Hz label");
        out_rate_label(60000, b, sizeof b);
        CHECK(!strcmp(b, "60 Hz"), "60 Hz label");
    }

    /* Refresh Sync row only with can_vsync_lock */
    go_live(ui);
    open_menu(ui);
    menu_goto(ui, 2, ROW_SET, UI_SET_VSYNC_LOCK);
    CHECK(ui_tabs[2].rows[ui->sel[2]].id != UI_SET_VSYNC_LOCK || ui_tabs[2].rows[ui->sel[2]].kind != ROW_SET, "Refresh Sync hidden");
    st.can_vsync_lock = 1; tick(ui);
    menu_goto(ui, 2, ROW_SET, UI_SET_VSYNC_LOCK);
    CHECK(ui_tabs[2].rows[ui->sel[2]].id == UI_SET_VSYNC_LOCK, "Refresh Sync shown with can_vsync_lock");
    CHECK(ui_get(ui, UI_SET_VSYNC_LOCK) == 2, "Refresh Sync AUTO by default");
    clear_calls();
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_VSYNC_LOCK) == 1 && last_set(UI_SET_VSYNC_LOCK) == 1, "Refresh Sync ON through ops->setting");
    clear_calls();
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_VSYNC_LOCK) == 0 && last_set(UI_SET_VSYNC_LOCK) == 0, "Refresh Sync OFF through ops->setting");
    clear_calls();
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_VSYNC_LOCK) == 2 && last_set(UI_SET_VSYNC_LOCK) == 2, "Refresh Sync back to AUTO (the list wraps)");

    /* keep on OK */
    menu_goto(ui, 2, ROW_RES, UI_SET_OUT_W);
    CHECK(ui_tabs[2].rows[ui->sel[2]].kind == ROW_RES, "on Resolution");
    clear_calls();
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN);
    CHECK(ui->editing && ui->oe_w == 2560 && count('O') == 0, "stepping applies nothing (%d)", ui->oe_w);
    key(ui, UI_KEY_OK);
    CHECK(last_apply(&w, &h, &m) && w == 2560 && h == 1440 && m == 0 && ui->v.oc_active && ui->v.oc_secs == 10,
          "OK sets 2560x1440 and asks (%dx%d %d)", w, h, m);
    CHECK(ui_get(ui, UI_SET_OUT_W) == 0, "not stored before the confirmation");
    clear_calls();
    key(ui, UI_KEY_UP); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_LEFT); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_REC);
    CHECK(ncalls == 0 && ui->v.oc_active && ui_screen(ui) == UI_SCREEN_MENU, "other keys do nothing while asking");
    adv(ui, 4000);
    CHECK(ui->v.oc_secs == 6, "countdown (%d)", ui->v.oc_secs);
    key(ui, UI_KEY_OK);
    CHECK(!ui->v.oc_active && count('O') == 0 && ui_get(ui, UI_SET_OUT_W) == 2560 && ui_get(ui, UI_SET_OUT_H) == 1440 &&
          ui_get(ui, UI_SET_OUT_MILLIHZ) == 0, "OK keeps and stores");

    /* revert on timeout */
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(last_apply(&w, &h, &m) && w == 1920 && ui->v.oc_active, "1920x1080 asked");
    clear_calls();
    adv(ui, 9900);
    CHECK(ui->v.oc_active && count('O') == 0, "still asking at 9.9 s");
    adv(ui, 200);
    CHECK(!ui->v.oc_active && last_apply(&w, &h, &m) && w == 2560 && h == 1440 && m == 0 && ui_get(ui, UI_SET_OUT_W) == 2560,
          "no OK within 10 s: back to 2560x1440");

    /* revert on ESC */
    key(ui, UI_KEY_OK); key(ui, UI_KEY_UP); key(ui, UI_KEY_OK);
    CHECK(last_apply(&w, &h, &m) && w == 3840 && ui->v.oc_active, "3840x2160 asked");
    clear_calls();
    key(ui, UI_KEY_ESC);
    CHECK(!ui->v.oc_active && last_apply(&w, &h, &m) && w == 2560 && ui_get(ui, UI_SET_OUT_W) == 2560 && ui_screen(ui) == UI_SCREEN_MENU,
          "ESC: back to 2560x1440, still in the menu");
    /* ESC while editing applies nothing */
    clear_calls();
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_ESC);
    CHECK(!ui->editing && count('O') == 0, "ESC in the row applies nothing");

    /* the rate row: rates of the chosen resolution; then the rate falls back when the resolution changes */
    menu_goto(ui, 2, ROW_RATE, UI_SET_OUT_MILLIHZ);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN);
    CHECK(ui->oe_mhz == 120000, "2560x1440 rates: AUTO, 60, 120 (%d)", ui->oe_mhz);
    key(ui, UI_KEY_DOWN);
    CHECK(ui->oe_mhz == 120000, "end of the list");
    key(ui, UI_KEY_OK); key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_OUT_MILLIHZ) == 120000, "120 Hz kept");
    menu_goto(ui, 2, ROW_RES, UI_SET_OUT_W);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN);
    CHECK(ui->oe_w == 1920 && ui->oe_mhz == 120000, "1920x1080 also has 120 Hz: kept");
    key(ui, UI_KEY_DOWN);
    CHECK(ui->oe_w == 1280 && ui->oe_mhz == 0, "1280x720 has no 120 Hz: rate back to AUTO");
    clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(last_apply(&w, &h, &m) && w == 1280 && h == 720 && m == 0, "1280x720 at AUTO rate asked");
    key(ui, UI_KEY_ESC);
    CHECK(last_apply(&w, &h, &m) && w == 2560 && m == 120000, "ESC: back to 2560x1440 @ 120");

    /* a mode that cannot be set: message, old mode back, nothing stored */
    fake_apply_fail = 1;
    clear_calls();
    key(ui, UI_KEY_OK); key(ui, UI_KEY_UP); key(ui, UI_KEY_OK);
    fake_apply_fail = 0;
    CHECK(!ui->v.oc_active && ui->v.out_msg && count('O') == 2 && last_apply(&w, &h, &m) && w == 2560 && ui_get(ui, UI_SET_OUT_W) == 2560,
          "a refused mode: message, old mode set again");
    adv(ui, 3100);
    CHECK(!ui->v.out_msg, "message gone after 3 s");

    /* the list changes while the row is open (another display) */
    key(ui, UI_KEY_OK); key(ui, UI_KEY_UP);
    CHECK(ui->editing && ui->oe_w == 3840, "editing at 3840x2160");
    fake_display(1);
    st.out_modes_gen++;
    clear_calls();
    tick(ui);
    CHECK(n_omodes_calls == 2 && ui->editing && ui->oe_w == 0 && ui->oe_mhz == 0, "list re-read, the edit stays open on AUTO");
    CHECK(last_apply(&w, &h, &m) && w == 0 && h == 0 && m == 0, "stored 2560x1440 not offered: AUTO applied");
    {
        int rw[8], rh[8];
        CHECK(out_res_list(ui, rw, rh) == 2, "two resolutions now");
    }
    key(ui, UI_KEY_DOWN);
    CHECK(ui->oe_w == 1920, "the new list is used");
    key(ui, UI_KEY_ESC);

    /* stored but not offered: shown as AUTO, the stored value is kept and comes back with the display */
    out_effective(ui, &w, &h, &m);
    CHECK(w == 0 && m == 0 && ui_get(ui, UI_SET_OUT_W) == 2560 && ui_get(ui, UI_SET_OUT_MILLIHZ) == 120000, "effective AUTO, stored 2560x1440@120");
    ui_save_now(ui);
    {
        FILE *f = fopen(path, "r");
        char buf[4096] = { 0 };
        size_t n = f ? fread(buf, 1, sizeof buf - 1, f) : 0;
        if (f) fclose(f);
        CHECK(n > 0 && strstr(buf, "out_w: 2560\n") && strstr(buf, "out_h: 1440\n") && strstr(buf, "out_millihz: 120000\n") &&
              strstr(buf, "vsync_lock: 2\n"), "file keeps out_w/out_h/out_millihz");
    }
    fake_display(0);
    st.out_modes_gen++;
    clear_calls();
    tick(ui);
    CHECK(last_apply(&w, &h, &m) && w == 2560 && h == 1440 && m == 120000, "the display is back: 2560x1440@120 applied");

    /* the list changing while the box is up drops the box; the stored mode stays */
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(ui->v.oc_active, "asking");
    st.out_modes_gen++; tick(ui);
    CHECK(!ui->v.oc_active && ui_get(ui, UI_SET_OUT_W) == 2560 && last_apply(&w, &h, &m) && w == 2560,
          "list change drops the question, stored mode applied");
    ui_free(ui);

    /* reload: stored values come back */
    clear_calls(); n_omodes_calls = 0;
    ui = ui_new(&ops_out, NULL, path);
    CHECK(count_set(UI_SET_OUT_W) == 0 && count_set(UI_SET_OUT_MILLIHZ) == 0 && last_set(UI_SET_VSYNC_LOCK) == 2,
          "display mode not sent through ops->setting; Refresh Sync is");
    tick(ui);
    CHECK(last_apply(&w, &h, &m) && w == 2560 && h == 1440 && m == 120000, "stored mode applied on the first tick");
    ui_invalidate(ui);
    CHECK(tick(ui) == 1, "ui_invalidate makes the next tick ask for a redraw");
    ui_free(ui);
    unlink(path);
}

/* SIGNAL > HDMI test: steps through ops->out_candidates, 10 s each; OK keeps, RIGHT / DOWN skips, ESC or the end
   puts the mode before back; SYSTEM > Screen shows st.screen_name / screen_why */
static void test_hdmi_test(void)
{
    int w, h, m;
    char buf[256];
    const char *path = "build/ui_test_hdmi.conf";
    unlink(path);
    st_default(); T = 1000; clear_calls();
    fake_display(0); fake_apply_fail = 0; fake_ncand = 3;
    ui_t *ui = ui_new(&ops_out_nocand, NULL, path);
    tick(ui);
    const ui_row_t *hr = NULL, *sr = NULL;
    for (int i = 0; i < ui_tabs[2].nrows; i++) if (ui_tabs[2].rows[i].kind == ROW_ACTION && ui_tabs[2].rows[i].id == ACT_HDMI_TEST) hr = &ui_tabs[2].rows[i];
    for (int i = 0; i < ui_tabs[4].nrows; i++) if (ui_tabs[4].rows[i].kind == ROW_INFO && ui_tabs[4].rows[i].id == INFO_SCREEN) sr = &ui_tabs[4].rows[i];
    CHECK(hr && !ui_row_visible(ui, hr), "HDMI test hidden without out_candidates");
    CHECK(sr && !ui_row_visible(ui, sr), "Screen hidden without st.screen_name");
    ui_free(ui);

    ui = ui_new(&ops_out, NULL, path);
    st.out_w = 1920; st.out_h = 1080; st.out_millihz = 50000;
    st.screen_name = "XREAL Air"; st.screen_why = "AUTO 1920x1080 120 Hz: fixed rates only.";
    tick(ui);
    CHECK(hr && ui_row_visible(ui, hr) && sr && ui_row_visible(ui, sr), "HDMI test and Screen shown");
    ui->val[UI_SET_OUT_W] = 0;
    open_menu(ui);
    menu_goto(ui, 4, ROW_INFO, INFO_SCREEN);
    ui_build_view(ui);
    CHECK(!strcmp(ui->v.screen_name, "XREAL Air") && !strcmp(ui_help_text(ui, sr, buf, sizeof buf), "AUTO 1920x1080 120 Hz: fixed rates only."),
          "Screen: the name, and why in the help line (%s)", ui_help_text(ui, sr, buf, sizeof buf));
    st.screen_why = NULL; tick(ui); ui_build_view(ui);
    CHECK(!strcmp(ui_help_text(ui, sr, buf, sizeof buf), sr->help), "Screen without a reason: the row's own help");

    menu_goto(ui, 2, ROW_ACTION, ACT_HDMI_TEST);
    CHECK(ui->tab == 2 && ui_tabs[2].rows[ui->sel[2]].id == ACT_HDMI_TEST && ui_tabs[2].rows[ui->sel[2]].kind == ROW_ACTION, "on HDMI test");
    clear_calls(); n_cand_calls = 0;
    key(ui, UI_KEY_OK);
    CHECK(n_cand_calls == 1 && ui->ht_active && last_apply(&w, &h, &m) && w == 1920 && h == 1080 && m == 120000 && count('O') == 1,
          "OK: the candidates read, the first set (%dx%d %d)", w, h, m);
    ui_build_view(ui);
    CHECK(ui->v.ht_active && ui->v.ht_i == 0 && ui->v.ht_n == 3 && ui->v.ht_secs == 10 && ui->v.ht_mhz == 120000, "the box: 1 of 3, 10 s");
    adv(ui, 9900);
    CHECK(count('O') == 1 && ui->ht_i == 0, "still the first at 9.9 s");
    adv(ui, 200);
    CHECK(count('O') == 2 && last_apply(&w, &h, &m) && m == 59940 && ui->ht_i == 1, "no OK in 10 s: the second (%d)", m);
    key(ui, UI_KEY_UP); key(ui, UI_KEY_LEFT); key(ui, UI_KEY_REC);
    CHECK(count('O') == 2 && ui->ht_active && ui_screen(ui) == UI_SCREEN_MENU, "UP, LEFT, REC do nothing during the test");
    key(ui, UI_KEY_RIGHT);
    CHECK(count('O') == 3 && last_apply(&w, &h, &m) && w == 1280 && m == 60000 && ui->ht_i == 2, "RIGHT: the next at once");
    ui_build_view(ui);
    CHECK(ui->v.ht_i == 2 && ui->v.ht_secs == 10, "3 of 3");
    adv(ui, 10100);
    CHECK(!ui->ht_active && count('O') == 4 && last_apply(&w, &h, &m) && w == 0 && h == 0 && m == 0 && ui_get(ui, UI_SET_OUT_W) == 0,
          "after the last without OK: the mode before (AUTO) is back, nothing stored");
    ui_build_view(ui);
    CHECK(ui->v.ht_msg == 2 && strstr(ui_help_text(ui, hr, buf, sizeof buf), "No mode kept") != NULL, "help: none kept");
    adv(ui, 5000);
    CHECK(!ui->v.ht_msg, "message gone");

    /* OK keeps the one on trial: stored as Resolution / Refresh rate, saved */
    clear_calls();
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN);
    CHECK(ui->ht_i == 1 && last_apply(&w, &h, &m) && m == 59940, "DOWN skips too");
    key(ui, UI_KEY_OK);
    CHECK(!ui->ht_active && ui_get(ui, UI_SET_OUT_W) == 1920 && ui_get(ui, UI_SET_OUT_H) == 1080 && ui_get(ui, UI_SET_OUT_MILLIHZ) == 59940 &&
          count('O') == 2, "OK keeps 1920x1080 59.94 Hz without another mode change");
    ui_build_view(ui);
    const char *hl = ui_help_text(ui, hr, buf, sizeof buf);
    CHECK(strstr(hl, "Kept 1920x1080 at 59.94 Hz") != NULL, "help: kept (%s)", hl);
    CHECK(ui_help_lines(ui, 720, hl) <= 2 && ui_help_lines(ui, 600, hl) <= 2 && ui_help_lines(ui, 1080, hl) <= 2, "the kept message fits two lines");
    ui_save_now(ui);
    {
        int back[UI_SET_COUNT]; set_defaults(back);
        CHECK(set_load(path, back, NULL) == 0 && back[UI_SET_OUT_W] == 1920 && back[UI_SET_OUT_MILLIHZ] == 59940, "kept mode saved");
    }

    /* ESC stops: the mode before (now the stored 1920x1080 59.94) is back */
    clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(ui->ht_active && last_apply(&w, &h, &m) && m == 120000, "test again: the first");
    key(ui, UI_KEY_ESC);
    CHECK(!ui->ht_active && last_apply(&w, &h, &m) && w == 1920 && m == 59940 && ui_get(ui, UI_SET_OUT_MILLIHZ) == 59940 &&
          ui_screen(ui) == UI_SCREEN_MENU, "ESC: the stored mode back, the menu stays");

    /* a mode that cannot be set is skipped; the display re-plugging keeps the mode on trial */
    clear_calls();
    fake_apply_fail = 1;
    key(ui, UI_KEY_OK);
    CHECK(!ui->ht_active && count('O') == 4 && ui->ht_msg == 2, "none can be set: three tries, then the mode before");
    fake_apply_fail = 0;
    clear_calls();
    key(ui, UI_KEY_OK);
    st.out_modes_gen++; tick(ui);
    CHECK(ui->ht_active && last_apply(&w, &h, &m) && m == 120000, "the list re-read during the test: the mode on trial set again");
    key(ui, UI_KEY_ESC);

    /* no candidates */
    fake_ncand = 0; clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(!ui->ht_active && count('O') == 0 && ui->ht_msg == 3, "no candidates: nothing set, a message");
    fake_ncand = 3;
    st.screen_name = NULL; st.screen_why = NULL;
    ui_free(ui);
    unlink(path);
}

/* every help line fits the menu's two help lines at every size the menu is drawn at */
static void test_help_fits(void)
{
    ui_t *ui = fresh(NULL);
    static const int heights[] = { 600, 720, 1080 };
    char buf[160];
    int bad = 0, n = 0;
    for (int pass = 0; pass < 10; pass++) {
        /* variants: plain, each Aspect value, Back to HD armed, the display-mode failure message, the diagnostic
           capture's four states (with the longest message each can show) */
        static const int dg[10] = { 0, 0, 0, 0, 0, 0, 1, 2, 3, -1 };
        ui->v.hd_armed = pass == 4;
        ui->v.out_msg = pass == 5;
        ui->v.diag = dg[pass];
        snprintf(ui->v.diag_msg, sizeof ui->v.diag_msg, "%s", pass == 8 ? "AnalogAscention_diag_20261129_075348.zip" : pass == 9 ? "the card could not be written" : "");
        ui->val[UI_SET_ASPECT] = pass < 3 ? pass : 0;
        for (int t = 0; t < UI_NTABS; t++)
            for (int i = 0; i < ui_tabs[t].nrows; i++) {
                const ui_row_t *r = &ui_tabs[t].rows[i];
                if (r->kind == ROW_HEADER) continue;
                const char *help = ui_help_text(ui, r, buf, sizeof buf);
                for (unsigned k = 0; k < sizeof heights / sizeof heights[0]; k++) {
                    int lines = ui_help_lines(ui, heights[k], help);
                    n++;
                    if (lines > 2) {
                        bad++;
                        printf("  help of %s needs %d lines at height %d: %s\n", r->label, lines, heights[k], help);
                    }
                }
            }
    }
    CHECK(bad == 0 && n > 100, "every help line fits in two lines at 600, 720 and 1080 (%d of %d too long)", bad, n);
    ui_free(ui);
}

/* SYSTEM > Diagnostic capture: hidden unless the receiver can, one OK = one request, none while one runs */
static void test_diag(void)
{
    ui_t *ui = fresh(NULL);
    open_menu(ui);
    const ui_row_t *dr = NULL;
    for (int i = 0; i < ui_tabs[4].nrows; i++) if (ui_tabs[4].rows[i].kind == ROW_ACTION && ui_tabs[4].rows[i].id == ACT_DIAG) dr = &ui_tabs[4].rows[i];
    CHECK(dr && !ui_row_visible(ui, dr), "Diagnostic capture hidden without st.can_diag");
    st.can_diag = 1; tick(ui);
    CHECK(dr && ui_row_visible(ui, dr), "Diagnostic capture shown with st.can_diag");
    menu_goto(ui, 4, ROW_ACTION, ACT_DIAG);
    const ui_row_t *r = &ui_tabs[4].rows[ui->sel[4]];
    CHECK(ui->tab == 4 && r->kind == ROW_ACTION && r->id == ACT_DIAG, "cursor on Diagnostic capture");
    clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(has_action(UI_ACT_DIAG_CAPTURE) && count('A') == 1, "OK asks for a capture");
    st.diag = 1; tick(ui); key(ui, UI_KEY_OK);
    CHECK(count('A') == 1, "OK while it captures does nothing");
    st.diag = 2; tick(ui); key(ui, UI_KEY_OK);
    CHECK(count('A') == 1, "OK while it writes does nothing");
    st.diag = 3; st.diag_msg = "AnalogAscention_diag_20261129_075348.zip"; tick(ui);
    char buf[160]; const char *h = ui_help_text(ui, r, buf, sizeof buf);
    CHECK(strstr(h, "AnalogAscention_diag_20261129_075348.zip") != NULL, "the help line names the saved file (%s)", h);
    key(ui, UI_KEY_OK);
    CHECK(count('A') == 2 && ui_screen(ui) == UI_SCREEN_MENU, "OK after a saved one takes another");
    st.diag = -1; st.diag_msg = "no card"; tick(ui);
    h = ui_help_text(ui, r, buf, sizeof buf);
    CHECK(strstr(h, "no card") != NULL, "the help line says why it failed (%s)", h);
    st.diag = 0; st.diag_msg = NULL; st.can_diag = 0;
    ui_free(ui);
}

static void test_followups(void)
{
    /* rec_play fails: stay on the list with a message for 3 s */
    ui_t *ui = fresh(NULL);
    fake_recs_make(3);
    open_recordings(ui);
    clear_calls();
    fake_play_fail = 1;
    key(ui, UI_KEY_OK);
    fake_play_fail = 0;
    CHECK(count('P') == 1 && ui_screen(ui) == UI_SCREEN_RECORDINGS && ui->v.rl_msg, "failed rec_play stays on the list with the message");
    adv(ui, 2900);
    CHECK(ui->v.rl_msg, "message still up at 2.9 s");
    adv(ui, 200);
    CHECK(!ui->v.rl_msg && tick(ui) == 1, "message gone after 3 s (redraw)");
    /* rec_play ok, but st.playing never comes: back to the list after 3 s, with STOP and the message */
    clear_calls();
    key(ui, UI_KEY_DOWN);
    key(ui, UI_KEY_OK);
    CHECK(ui_screen(ui) == UI_SCREEN_PLAYER, "rec_play ok: player screen");
    adv(ui, 2900);
    CHECK(ui_screen(ui) == UI_SCREEN_PLAYER, "still waiting at 2.9 s");
    adv(ui, 200);
    CHECK(ui_screen(ui) == UI_SCREEN_RECORDINGS && ui->v.rl_msg && last_player(NULL) == UI_PLAYER_STOP && ui->rl_sel == 1,
          "player never started: back on the same row with the message");
    /* starting within 3 s keeps the player */
    adv(ui, 3100);
    key(ui, UI_KEY_OK);
    adv(ui, 2000);
    st.playing = 1;
    adv(ui, 3000);
    CHECK(ui_screen(ui) == UI_SCREEN_PLAYER && !ui->rl_msg, "a player that starts in time stays");
    key(ui, UI_KEY_ESC);
    st.playing = 0; tick(ui);
    CHECK(!ui->v.rl_msg, "no message after a normal stop");
    ui_free(ui);

    /* heat: HOT from 70 C (off below 67 C) or whenever the CPU clock is capped, in the live view only */
    ui = fresh(NULL);
    go_live(ui);
    ui->val[UI_SET_BANNER] = 0;
    adv(ui, 5000);
    CHECK(!ui->v.heat && ui_overlay_empty(ui), "47 C: no heat mark");
    st.temp_c = 70; tick(ui);
    CHECK(ui->v.heat && ui->v.heat_c == 70 && !ui->v.heat_mhz && !ui_overlay_empty(ui), "70 C: HOT");
    st.temp_c = 68; tick(ui);
    CHECK(ui->v.heat, "68 C: still HOT (hysteresis)");
    st.temp_c = 66; tick(ui);
    CHECK(!ui->v.heat, "66 C: off");
    st.cpu_cap_mhz = 1416; tick(ui);
    CHECK(ui->v.heat && ui->v.heat_mhz == 1416, "the CPU clock capped: HOT with the clock");
    key(ui, UI_KEY_OK); tick(ui);
    CHECK(!ui->v.heat, "not over the channel list");
    st.cpu_cap_mhz = 0; st.temp_c = 47;
    ui_free(ui);

    /* REC always shows the banner, even with Banner OFF; the REC mark while recording */
    ui = fresh(NULL);
    go_live(ui);
    ui->val[UI_SET_BANNER] = 0;
    adv(ui, 5000);
    CHECK(!ui->v.banner && !ui->v.rec_mark, "nothing on screen");
    clear_calls();
    key(ui, UI_KEY_REC);
    CHECK(has_action(UI_ACT_RECORD_TOGGLE) && ui->v.banner, "REC with Banner OFF shows the banner");
    st.recording = 1; st.rec_seconds = 1;
    adv(ui, 3900);
    CHECK(ui->v.banner && !ui->v.rec_mark, "banner for 4 s, no mark under it");
    adv(ui, 200);
    CHECK(!ui->v.banner && ui->v.rec_mark, "after 4 s the REC mark stays");
    ui_surface_t s = { surf_px, 1280, 720, 1280 };
    ui_draw(ui, &s);
    st.rec_seconds = 2; tick(ui);
    CHECK(tick(ui) == 1, "the mark's clock redraws");
    ui_draw(ui, &s);
    ui->val[UI_SET_REC_MARK] = 0;
    tick(ui);
    CHECK(!ui->v.rec_mark && !ui->v.rec, "Recording mark OFF: clean picture");
    ui->val[UI_SET_REC_MARK] = 1;
    /* stopping by the receiver (edge of st.recording) also shows the banner */
    st.recording = 0; tick(ui);
    CHECK(ui->v.banner && !ui->v.rec_mark, "recording stopped: banner");
    adv(ui, 4100);
    CHECK(!ui->v.banner, "banner gone again");
    /* from the menu: Record row, then back to live within 4 s */
    key(ui, UI_KEY_OK);
    for (int i = 0; i < 12 && ui->pc_row != 11; i++) key(ui, UI_KEY_DOWN);
    key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_OK);
    for (int i = 0; i < 3; i++) key(ui, UI_KEY_RIGHT);
    clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(has_action(UI_ACT_RECORD_TOGGLE), "Record row toggles");
    st.recording = 1; tick(ui);
    key(ui, UI_KEY_ESC); key(ui, UI_KEY_ESC);
    CHECK(ui_screen(ui) == UI_SCREEN_LIVE && ui->v.banner, "banner after starting from the menu");
    /* the Recording mark row is in the DVR tab and steps through the menu */
    key(ui, UI_KEY_OK);
    for (int i = 0; i < 12 && ui->pc_row != 11; i++) key(ui, UI_KEY_DOWN);
    key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_OK);
    key(ui, UI_KEY_UP);
    CHECK(ui_tabs[3].rows[ui->sel[3]].id == UI_SET_REC_MARK && ui_tabs[3].rows[ui->sel[3]].kind == ROW_SET, "Recording mark is the last DVR row");
    clear_calls();
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_REC_MARK) == 0 && last_set(UI_SET_REC_MARK) == 0, "Recording mark set OFF in the menu");
    CHECK(!strcmp(ui_setting_key(UI_SET_REC_MARK), "rec_mark") && UI_SET_REC_MARK == UI_SET_DEBUG_LOG + 1, "rec_mark key, appended after debug_log");
    ui_free(ui);

    /* ESC shows the banner with Banner OFF set through the menu, and it is drawn */
    ui = fresh(NULL);
    go_live(ui);
    key(ui, UI_KEY_OK);
    for (int i = 0; i < 12 && ui->pc_row != 11; i++) key(ui, UI_KEY_DOWN);
    key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_OK);
    key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT);
    for (int i = 0; i < 1; i++) key(ui, UI_KEY_DOWN);
    CHECK(ui->tab == 2 && ui_tabs[2].rows[ui->sel[2]].id == UI_SET_BANNER, "on the Banner row");
    key(ui, UI_KEY_OK); key(ui, UI_KEY_UP); key(ui, UI_KEY_OK);
    CHECK(ui_get(ui, UI_SET_BANNER) == 0, "Banner OFF");
    key(ui, UI_KEY_ESC); key(ui, UI_KEY_ESC);
    adv(ui, 5000);
    st.khz = 5760000; tick(ui);
    CHECK(ui_screen(ui) == UI_SCREEN_LIVE && !ui->v.banner, "Banner OFF: no banner on a channel change");
    key(ui, UI_KEY_UP);
    CHECK(!ui->v.banner, "Banner OFF: arrows show nothing");
    key(ui, UI_KEY_ESC);
    ui_draw(ui, &s);
    CHECK(ui->v.banner && surf_px[650 * 1280 + 300] != 0, "Banner OFF: ESC shows the banner (drawn)");
    adv(ui, 4100);
    ui_draw(ui, &s);
    CHECK(!ui->v.banner && surf_px[650 * 1280 + 300] == 0, "and hides it after 4 s");
    ui_free(ui);

    /* opening is harmless: panel on FREQUENCY, menu never on Auto search / Reset picture */
    ui = fresh(NULL);
    go_live(ui);
    st.khz = 5741000; ui->val[UI_SET_FREQ_MHZ] = 5741; tick(ui);
    key(ui, UI_KEY_OK);
    CHECK(ui->pc_row == 11 && ui->pc_btn == 1, "off the table: also opens on FREQUENCY");
    key(ui, UI_KEY_UP);
    CHECK(ui->pc_row == 10, "off the table: UP enters the bottom band");
    key(ui, UI_KEY_ESC);
    st.khz = 5740000; ui->val[UI_SET_FREQ_MHZ] = 5740; tick(ui);
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN);
    CHECK(ui->pc_row == 0, "DOWN from the fresh buttons wraps to band A");
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_UP); key(ui, UI_KEY_UP);
    CHECK(ui->pc_row == 11, "back on the buttons");
    key(ui, UI_KEY_UP);
    CHECK(ui->pc_row == 10, "after the grid was used, UP from the buttons goes to the bottom band");
    to_button(ui, 2); key(ui, UI_KEY_OK);
    for (int i = 0; i < 4; i++) key(ui, UI_KEY_DOWN);
    CHECK(ui->tab == 0 && ui_tabs[0].rows[ui->sel[0]].id == ACT_SEARCH, "on Auto search");
    key(ui, UI_KEY_ESC);
    to_button(ui, 2); key(ui, UI_KEY_OK);
    CHECK(ui_screen(ui) == UI_SCREEN_MENU && ui->sel[0] == 0, "reopened menu is back on Band, not Auto search");
    ui_free(ui);

    /* RECEPTION: Diversity only with a radio image that can switch per line (st.can_diversity); keys, defaults,
       Fade hold's values in ms, Narrow filter between Weak signal assist and Fade hold, Reception log in the DVR tab
       before Recording mark */
    {
        int has_div = 0, has_weak = 0, has_hold = 0, log_before_mark = 0, narrow_at = -1, weak_at = -1, hold_at = -1;
        for (int i = 0; i < ui_tabs[2].nrows; i++) {
            has_div |= ui_tabs[2].rows[i].id == UI_SET_DIVERSITY && ui_tabs[2].rows[i].kind == ROW_SET;
            has_weak |= ui_tabs[2].rows[i].id == UI_SET_WEAK_ASSIST && ui_tabs[2].rows[i].kind == ROW_SET;
            has_hold |= ui_tabs[2].rows[i].id == UI_SET_FADE_HOLD && ui_tabs[2].rows[i].kind == ROW_SET;
            if (ui_tabs[2].rows[i].kind == ROW_SET) {
                if (ui_tabs[2].rows[i].id == UI_SET_NARROW) narrow_at = i;
                if (ui_tabs[2].rows[i].id == UI_SET_WEAK_ASSIST) weak_at = i;
                if (ui_tabs[2].rows[i].id == UI_SET_FADE_HOLD) hold_at = i;
            }
        }
        CHECK(weak_at >= 0 && narrow_at > weak_at && hold_at > narrow_at, "Narrow filter row between Weak signal assist and Fade hold");
        for (int i = 0; i + 1 < ui_tabs[3].nrows; i++)
            log_before_mark |= ui_tabs[3].rows[i].id == UI_SET_RXLOG && ui_tabs[3].rows[i + 1].id == UI_SET_REC_MARK;
        CHECK(has_div && has_weak && has_hold && log_before_mark, "reception rows in SIGNAL, Reception log before Recording mark in DVR");
        ui = fresh(NULL);
        /* settings version 6: the owner's flown settings are the defaults (narrow AUTO, assist AUTO, hold 1 s) */
        CHECK(ui_get(ui, UI_SET_DIVERSITY) == 2 && ui_get(ui, UI_SET_WEAK_ASSIST) == 1 && ui_get(ui, UI_SET_FADE_HOLD) == 1000 && ui_get(ui, UI_SET_RXLOG) == 1 &&
              ui_get(ui, UI_SET_NARROW) == 1 && ui_setdesc[UI_SET_SAMPLE_PATH].def == 1, "reception defaults: PER LINE, assist AUTO, hold 1 s, log WITH DVR, narrow AUTO, sample path DMA");
        CHECK(!strcmp(ui_setting_key(UI_SET_NARROW), "narrow_filter") && !strcmp(ui_setting_key(UI_SET_SAMPLE_PATH), "sample_path"), "narrow filter and sample path keys");
        {   /* Sample path: the last row, after Fade hold, STANDARD named as the fallback; kept in the settings file */
            int at = -1;
            for (int i = 0; i < ui_tabs[2].nrows; i++) if (ui_tabs[2].rows[i].kind == ROW_SET && ui_tabs[2].rows[i].id == UI_SET_SAMPLE_PATH) at = i;
            CHECK(at == ui_tabs[2].nrows - 1 && at > hold_at && strstr(ui_tabs[2].rows[at].help, "STANDARD is the fallback"), "Sample path the last row, STANDARD the fallback");
            int v[UI_SET_COUNT]; set_defaults(v);
            v[UI_SET_SAMPLE_PATH] = 1; v[UI_SET_NARROW] = 2; v[UI_SET_WEAK_ASSIST] = 0; v[UI_SET_FADE_HOLD] = 0;
            const char *tp = "build/ui_test_ws.conf";
            int back[UI_SET_COUNT]; set_defaults(back);
            CHECK(set_save(tp, v, NULL) == 0 && set_load(tp, back, NULL) == 0 && back[UI_SET_SAMPLE_PATH] == 1 && back[UI_SET_NARROW] == 2 &&
                  back[UI_SET_WEAK_ASSIST] == 0 && back[UI_SET_FADE_HOLD] == 0, "version 6: OFF choices saved and read back as they are");
            /* Refresh Sync: version 7 keeps OFF; version 6 wrote OFF (its default, the row hidden) into every file: ON now */
            v[UI_SET_VSYNC_LOCK] = 0; set_defaults(back);
            CHECK(set_save(tp, v, NULL) == 0 && set_load(tp, back, NULL) == 0 && back[UI_SET_VSYNC_LOCK] == 0, "version 7: Refresh Sync OFF kept");
            {
                FILE *f6 = fopen(tp, "w");
                if (f6) { fputs("# AnalogAscention settings\nsettings_version: 6\nvsync_lock: 0\naspect: 1\n", f6); fclose(f6); }
                set_defaults(back);
                CHECK(set_load(tp, back, NULL) == 0 && back[UI_SET_VSYNC_LOCK] == 2 && back[UI_SET_ASPECT] == 1, "version 6 file: Refresh Sync OFF moves to AUTO (ON, then AUTO)");
                f6 = fopen(tp, "w");
                if (f6) { fputs("# AnalogAscention settings\nsettings_version: 6\nvsync_lock: 1\n", f6); fclose(f6); }
                set_defaults(back);
                CHECK(set_load(tp, back, NULL) == 0 && back[UI_SET_VSYNC_LOCK] == 2, "version 6 file: Refresh Sync ON (the default) moves to AUTO");
                /* version 8 wrote ON (its default) into every file: AUTO now; OFF stays; version 9 keeps ON */
                f6 = fopen(tp, "w");
                if (f6) { fputs("# AnalogAscention settings\nsettings_version: 8\nvsync_lock: 1\n", f6); fclose(f6); }
                set_defaults(back);
                CHECK(set_load(tp, back, NULL) == 0 && back[UI_SET_VSYNC_LOCK] == 2, "version 8 file: Refresh Sync ON moves to AUTO");
                f6 = fopen(tp, "w");
                if (f6) { fputs("# AnalogAscention settings\nsettings_version: 8\nvsync_lock: 0\n", f6); fclose(f6); }
                set_defaults(back);
                CHECK(set_load(tp, back, NULL) == 0 && back[UI_SET_VSYNC_LOCK] == 0, "version 8 file: Refresh Sync OFF kept");
                {
                    int v9[UI_SET_COUNT]; set_defaults(v9); v9[UI_SET_VSYNC_LOCK] = 1; set_defaults(back);
                    CHECK(set_save(tp, v9, NULL) == 0 && set_load(tp, back, NULL) == 0 && back[UI_SET_VSYNC_LOCK] == 1, "version 9: Refresh Sync ON kept");
                }
                /* Sample path: version 7 wrote STANDARD (its default) into every file: DMA now; version 8 keeps STANDARD */
                f6 = fopen(tp, "w");
                if (f6) { fputs("# AnalogAscention settings\nsettings_version: 7\nsample_path: 0\n", f6); fclose(f6); }
                set_defaults(back); back[UI_SET_SAMPLE_PATH] = 0;
                CHECK(set_load(tp, back, NULL) == 0 && back[UI_SET_SAMPLE_PATH] == 0, "version 7 file: STANDARD not taken (the default stays)");
                set_defaults(back);
                CHECK(set_load(tp, back, NULL) == 0 && back[UI_SET_SAMPLE_PATH] == 1, "version 7 file: STANDARD moves to DMA");
                int v8[UI_SET_COUNT]; set_defaults(v8); v8[UI_SET_SAMPLE_PATH] = 0; set_defaults(back);
                CHECK(set_save(tp, v8, NULL) == 0 && set_load(tp, back, NULL) == 0 && back[UI_SET_SAMPLE_PATH] == 0, "version 8: STANDARD kept");
            }
            /* version 5 wrote OFF (its default) for narrow, assist and hold into every file: those move to the new defaults;
               other choices and the sample path are kept; the four decoder keys of version 5 are ignored */
            FILE *f = fopen(tp, "w");
            if (f) { fputs("# AnalogAscention settings\nsettings_version: 5\nnarrow_filter: 0\nweak_assist: 0\nfade_hold_ms: 0\nsample_path: 1\n"
                           "narrow_colour: 0\nrobust_levels: 0\nclick_repair: 0\nlow_signal_sync: 0\n", f); fclose(f); }
            set_defaults(back);
            CHECK(set_load(tp, back, NULL) == 0 && back[UI_SET_NARROW] == 1 && back[UI_SET_WEAK_ASSIST] == 1 && back[UI_SET_FADE_HOLD] == 1000 &&
                  back[UI_SET_SAMPLE_PATH] == 1, "version 5 file: OFF moves to AUTO / AUTO / 1 s, sample path kept");
            f = fopen(tp, "w");
            if (f) { fputs("# AnalogAscention settings\nsettings_version: 5\nnarrow_filter: 2\nfade_hold_ms: 500\n", f); fclose(f); }
            set_defaults(back);
            CHECK(set_load(tp, back, NULL) == 0 && back[UI_SET_NARROW] == 2 && back[UI_SET_FADE_HOLD] == 500, "version 5 file: ALWAYS and 0.5 s kept");
            remove(tp);
        }
        CHECK(!strcmp(ui_setting_key(UI_SET_DIVERSITY), "diversity") && !strcmp(ui_setting_key(UI_SET_WEAK_ASSIST), "weak_assist") &&
              !strcmp(ui_setting_key(UI_SET_FADE_HOLD), "fade_hold_ms") && !strcmp(ui_setting_key(UI_SET_RXLOG), "reception_log"), "reception test keys");
        const ui_row_t dv = { ROW_SET, UI_SET_DIVERSITY, "Diversity", NULL, LV_BASIC };
        st.can_diversity = 0; tick(ui);
        CHECK(!ui_row_visible(ui, &dv), "Diversity hidden without a radio image that can");
        st.can_diversity = 1; tick(ui);
        CHECK(ui_row_visible(ui, &dv), "Diversity shown with one");
        st.can_diversity = 0;
        ui_free(ui);
    }
    /* PICTURE > DMA detail: right after Sharpness, shown only with Sample path DMA; STANDARD (0) by default and for a
       file without the key; saved and read back; sent through ops->setting at start and when stepped; Reset picture
       puts it back */
    {
        int sharp_at = -1, det_at = -1;
        for (int i = 0; i < ui_tabs[1].nrows; i++) if (ui_tabs[1].rows[i].kind == ROW_SET) {
            if (ui_tabs[1].rows[i].id == UI_SET_SHARPNESS) sharp_at = i;
            if (ui_tabs[1].rows[i].id == UI_SET_DMA_DETAIL) det_at = i;
        }
        CHECK(sharp_at >= 0 && det_at == sharp_at + 1, "DMA detail row right after Sharpness");
        char b0[32], b1[32], b2[32];
        set_label(UI_SET_DMA_DETAIL, 0, b0, sizeof b0); set_label(UI_SET_DMA_DETAIL, 1, b1, sizeof b1); set_label(UI_SET_DMA_DETAIL, 2, b2, sizeof b2);
        CHECK(!strcmp(ui_setting_key(UI_SET_DMA_DETAIL), "dma_detail") && !strcmp(b0, "STANDARD") && !strcmp(b1, "FINE") && !strcmp(b2, "CRISP") &&
              !set_valid(UI_SET_DMA_DETAIL, 5) && ui_setdesc[UI_SET_DMA_DETAIL].picture, "dma_detail key, STANDARD / FINE / CRISP, no mode 5, a picture setting");
        ui = fresh(NULL);
        CHECK(ui_get(ui, UI_SET_DMA_DETAIL) == 0 && last_set(UI_SET_DMA_DETAIL) == 0, "DMA detail STANDARD by default, sent at start");
        const ui_row_t *dr = &ui_tabs[1].rows[det_at];
        CHECK(!ui_row_visible(ui, dr), "DMA detail hidden with Sample path STANDARD");
        open_menu(ui);
        menu_goto(ui, 1, ROW_SET, UI_SET_SHARPNESS); key(ui, UI_KEY_DOWN);
        CHECK(ui_tabs[1].rows[ui->sel[1]].id == UI_SET_NOISE_REDUCTION, "DOWN from Sharpness skips the hidden row");
        ui->val[UI_SET_SAMPLE_PATH] = 1; tick(ui);
        CHECK(ui_row_visible(ui, dr), "DMA detail shown with Sample path DMA");
        {   /* Audio (SIGNAL, just above Sample path): OFF by default, shown with Sample path DMA only, sent live, kept in the file */
            int au_at = -1; char a0[32], a1[32], a2[32];
            for (int i = 0; i < ui_tabs[2].nrows; i++) if (ui_tabs[2].rows[i].kind == ROW_SET && ui_tabs[2].rows[i].id == UI_SET_AUDIO) au_at = i;
            set_label(UI_SET_AUDIO, 0, a0, sizeof a0); set_label(UI_SET_AUDIO, 1, a1, sizeof a1); set_label(UI_SET_AUDIO, 2, a2, sizeof a2);
            CHECK(au_at == ui_tabs[2].nrows - 2 && !strcmp(ui_setting_key(UI_SET_AUDIO), "audio") && !strcmp(a0, "OFF") && !strcmp(a1, "ON (6.5 MHz)") && !strcmp(a2, "ON (6.0 MHz)") &&
                  !set_valid(UI_SET_AUDIO, 3) && !ui_setdesc[UI_SET_AUDIO].picture, "audio key, OFF / ON (6.5 MHz) / ON (6.0 MHz), the row above Sample path");
            CHECK(ui_get(ui, UI_SET_AUDIO) == 0 && ui_row_visible(ui, &ui_tabs[2].rows[au_at]), "Audio OFF by default, shown with Sample path DMA");
            ui->val[UI_SET_SAMPLE_PATH] = 0; CHECK(!ui_row_visible(ui, &ui_tabs[2].rows[au_at]), "Audio hidden with Sample path STANDARD"); ui->val[UI_SET_SAMPLE_PATH] = 1;
            int v2[UI_SET_COUNT], b2_[UI_SET_COUNT]; set_defaults(v2); v2[UI_SET_AUDIO] = 2; set_defaults(b2_);
            CHECK(set_save("build/ui_test_audio.conf", v2, NULL) == 0 && set_load("build/ui_test_audio.conf", b2_, NULL) == 0 && b2_[UI_SET_AUDIO] == 2, "audio saved and read back");
        }
        {   /* USB video (SYSTEM, below Debug log): OFF by default and with a file from before it, shown always, kept in the file */
            int uv_at = -1; char a0[32], a1[32];
            for (int i = 0; i < ui_tabs[4].nrows; i++) if (ui_tabs[4].rows[i].kind == ROW_SET && ui_tabs[4].rows[i].id == UI_SET_USB_VIDEO) uv_at = i;
            set_label(UI_SET_USB_VIDEO, 0, a0, sizeof a0); set_label(UI_SET_USB_VIDEO, 1, a1, sizeof a1);
            CHECK(uv_at > 0 && ui_tabs[4].rows[uv_at - 1].id == UI_SET_DEBUG_LOG && !strcmp(ui_setting_key(UI_SET_USB_VIDEO), "usb_video") && !strcmp(a0, "OFF") &&
                  !strcmp(a1, "ON") && !set_valid(UI_SET_USB_VIDEO, 2) && !ui_setdesc[UI_SET_USB_VIDEO].picture, "usb_video key, OFF / ON, the row below Debug log");
            CHECK(uv_at > 0 && ui_get(ui, UI_SET_USB_VIDEO) == 0 && ui_row_visible(ui, &ui_tabs[4].rows[uv_at]), "USB video OFF by default, shown");
            int v3[UI_SET_COUNT], b3[UI_SET_COUNT]; set_defaults(v3); v3[UI_SET_USB_VIDEO] = 1; set_defaults(b3);
            CHECK(set_save("build/ui_test_usbvideo.conf", v3, NULL) == 0 && set_load("build/ui_test_usbvideo.conf", b3, NULL) == 0 && b3[UI_SET_USB_VIDEO] == 1, "usb_video saved and read back");
            FILE *f = fopen("build/ui_test_usbvideo_old.conf", "w");
            if (f) { fputs("# AnalogAscention settings\nsettings_version: 8\nsample_path: 1\n", f); fclose(f); }
            set_defaults(b3);
            CHECK(set_load("build/ui_test_usbvideo_old.conf", b3, NULL) == 0 && b3[UI_SET_USB_VIDEO] == 0, "a file from before USB video: OFF");
        }
        menu_goto(ui, 1, ROW_SET, UI_SET_SHARPNESS); key(ui, UI_KEY_DOWN);
        CHECK(ui_tabs[1].rows[ui->sel[1]].id == UI_SET_DMA_DETAIL, "DOWN from Sharpness lands on DMA detail");
        clear_calls();
        key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_DOWN); key(ui, UI_KEY_OK);
        CHECK(ui_get(ui, UI_SET_DMA_DETAIL) == 2 && last_set(UI_SET_DMA_DETAIL) == 2, "stepped to CRISP, sent live (%d)", ui_get(ui, UI_SET_DMA_DETAIL));
        const char *tp = "build/ui_test_dmadet.conf";
        int v[UI_SET_COUNT], back[UI_SET_COUNT];
        memcpy(v, ui->val, sizeof v); set_defaults(back);
        CHECK(set_save(tp, v, NULL) == 0 && set_load(tp, back, NULL) == 0 && back[UI_SET_DMA_DETAIL] == 2 && back[UI_SET_SAMPLE_PATH] == 1,
              "dma_detail saved and read back");
        FILE *f = fopen(tp, "w");   /* a version 6 file from before the setting: the default stays, the rest as it was */
        if (f) { fputs("# AnalogAscention settings\nsettings_version: 6\nsharpness: 3\nsample_path: 1\n", f); fclose(f); }
        set_defaults(back);
        CHECK(set_load(tp, back, NULL) == 0 && back[UI_SET_DMA_DETAIL] == 0 && back[UI_SET_SHARPNESS] == 3 && back[UI_SET_SAMPLE_PATH] == 1,
              "a file without dma_detail: STANDARD");
        f = fopen(tp, "w");
        if (f) { fputs("settings_version: 6\ndma_detail: 5\n", f); fclose(f); }
        set_defaults(back);
        CHECK(set_load(tp, back, NULL) == 0 && back[UI_SET_DMA_DETAIL] == 0, "dma_detail 5 (the line comb) not taken from a file");
        remove(tp);
        menu_goto(ui, 1, ROW_ACTION, ACT_RESET); clear_calls();
        key(ui, UI_KEY_OK);
        CHECK(ui_get(ui, UI_SET_DMA_DETAIL) == 0 && last_set(UI_SET_DMA_DETAIL) == 0 && ui_get(ui, UI_SET_SAMPLE_PATH) == 1,
              "Reset picture: DMA detail back to STANDARD, sample path kept");
        ui_free(ui);
    }
    /* the Antenna row only when the radio can hold an antenna (st.can_force_antenna) */
    ui = fresh(NULL);
    open_menu(ui);
    key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT);
    CHECK(ui->tab == 2 && ui_tabs[2].rows[ui->sel[2]].id == UI_SET_GAIN, "Antenna hidden: the SIGNAL tab opens on Gain");
    key(ui, UI_KEY_UP);
    CHECK(ui_tabs[2].rows[ui->sel[2]].id == UI_SET_SAMPLE_PATH && ui_tabs[2].rows[ui->sel[2]].kind == ROW_SET,
          "UP from Gain wraps past the hidden Antenna row (to the last row, RECEPTION > Sample path)");
    st.can_force_antenna = 1;
    tick(ui);
    key(ui, UI_KEY_DOWN);
    CHECK(ui_tabs[2].rows[ui->sel[2]].id == UI_SET_ANTENNA, "can_force_antenna = 1 shows the Antenna row");
    clear_calls();
    key(ui, UI_KEY_OK); key(ui, UI_KEY_DOWN);
    CHECK(ui->editing && last_set(UI_SET_ANTENNA) == 1, "Antenna editable when shown");
    st.can_force_antenna = 0;
    CHECK(tick(ui) == 1 && !ui->editing && ui_tabs[2].rows[ui->sel[2]].id == UI_SET_GAIN,
          "the row going away ends the edit and moves the cursor to Gain");
    ui_free(ui);
}

static void test_recordings(void)
{
    /* without the callbacks the Recordings row is hidden: DOWN from Record lands on Quality */
    ui_t *ui = fresh(NULL);
    open_menu(ui);
    for (int i = 0; i < 3; i++) key(ui, UI_KEY_RIGHT);
    key(ui, UI_KEY_DOWN);
    CHECK(ui->tab == 3 && ui->sel[3] == 2, "Recordings hidden without callbacks (row %d)", ui->sel[3]);
    key(ui, UI_KEY_UP); key(ui, UI_KEY_UP);
    CHECK(ui->sel[3] == ui_tabs[3].nrows - 1, "UP wraps past the hidden row (row %d)", ui->sel[3]);
    ui_free(ui);

    /* 0 recordings */
    ui = fresh(NULL);
    fake_recs_make(0);
    open_dvr(ui);
    key(ui, UI_KEY_DOWN);
    CHECK(ui->sel[3] == 1, "Recordings row right after Record");
    CHECK(n_count_calls == 1 && n_info_calls == 0, "menu reads only the count (%d, %d)", n_count_calls, n_info_calls);
    key(ui, UI_KEY_OK);
    CHECK(ui_screen(ui) == UI_SCREEN_RECORDINGS && ui->nrecs == 0, "RECORDINGS screen, empty");
    clear_calls();
    key(ui, UI_KEY_OK); key(ui, UI_KEY_REC); key(ui, UI_KEY_REC); key(ui, UI_KEY_DOWN);
    CHECK(ncalls == 0 && ui_screen(ui) == UI_SCREEN_RECORDINGS, "empty list: OK/REC/DOWN do nothing (%d calls)", ncalls);
    key(ui, UI_KEY_ESC);
    CHECK(ui_screen(ui) == UI_SCREEN_MENU && ui->tab == 3 && ui->sel[3] == 1, "ESC back to the menu");
    ui_free(ui);

    /* 1 recording: OK plays it */
    ui = fresh(NULL);
    fake_recs_make(1);
    open_recordings(ui);
    clear_calls();
    key(ui, UI_KEY_DOWN); key(ui, UI_KEY_UP);
    CHECK(ui->rl_sel == 0, "one row: the cursor stays");
    key(ui, UI_KEY_OK);
    CHECK(count('P') == 1 && count_kind_a('P', 0) == 1 && ui_screen(ui) == UI_SCREEN_PLAYER, "OK plays recording 0");
    ui_free(ui);

    /* 3 recordings: moving stops at the ends */
    ui = fresh(NULL);
    fake_recs_make(3);
    open_recordings(ui);
    for (int i = 0; i < 5; i++) key(ui, UI_KEY_DOWN);
    CHECK(ui->rl_sel == 2 && ui->rl_first == 0, "3 rows: stops at the last (%d)", ui->rl_sel);
    for (int i = 0; i < 5; i++) key(ui, UI_KEY_UP);
    CHECK(ui->rl_sel == 0, "3 rows: stops at the first");
    ui_free(ui);

    /* 40 recordings: scrolling, and the list is read only when needed */
    ui = fresh(NULL);
    fake_recs_make(40);
    open_dvr(ui);
    key(ui, UI_KEY_DOWN);
    int c0 = n_count_calls, i0 = n_info_calls;
    key(ui, UI_KEY_OK);
    CHECK(ui->nrecs == 40 && n_count_calls == c0 + 1 && n_info_calls == i0 + 40, "40 rows read once (%d, %d)",
          n_count_calls - c0, n_info_calls - i0);
    CHECK(!strcmp(ui->recs[0].name, fake_recs[0].name), "newest first");
    for (int i = 0; i < 9; i++) key(ui, UI_KEY_DOWN);
    CHECK(ui->rl_sel == 9 && ui->rl_first == 0, "row 10 still on the first page");
    key(ui, UI_KEY_DOWN);
    CHECK(ui->rl_sel == 10 && ui->rl_first == 1, "row 11 scrolls by one (first %d)", ui->rl_first);
    for (int i = 0; i < 50; i++) key(ui, UI_KEY_DOWN);
    CHECK(ui->rl_sel == 39 && ui->rl_first == 30, "end of the list (sel %d first %d)", ui->rl_sel, ui->rl_first);
    for (int i = 0; i < 5; i++) key(ui, UI_KEY_UP);
    CHECK(ui->rl_sel == 34 && ui->rl_first == 30, "UP within the page");
    for (int i = 0; i < 10; i++) key(ui, UI_KEY_UP);
    CHECK(ui->rl_sel == 24 && ui->rl_first == 24, "UP scrolls back (first %d)", ui->rl_first);
    c0 = n_count_calls; i0 = n_info_calls;
    adv(ui, 3000);
    CHECK(n_count_calls == c0 && n_info_calls == i0, "no list reads per tick");
    st.rec_changed++;
    tick(ui);
    CHECK(n_count_calls == c0 + 1 && n_info_calls == i0 + 40, "rec_changed re-reads the list");
    CHECK(ui->rl_sel == 24, "selection kept over a re-read");

    /* delete: REC asks, a second REC within 5 s deletes, the list is re-read */
    clear_calls();
    key(ui, UI_KEY_REC);
    CHECK(count('D') == 0 && count('A') == 0 && ui->v.del_armed, "first REC only asks (no record toggle)");
    c0 = n_count_calls;
    key(ui, UI_KEY_REC);
    CHECK(count('D') == 1 && count_kind_a('D', 24) == 1 && ui->nrecs == 39 && n_count_calls == c0 + 1,
          "second REC deletes row 24 and re-reads (%d left)", ui->nrecs);
    CHECK(!ui->v.del_armed && ui->rl_sel == 24, "question gone, cursor on the next one");
    clear_calls();
    key(ui, UI_KEY_REC);
    adv(ui, 5100);
    CHECK(!ui->v.del_armed, "the question times out after 5 s");
    key(ui, UI_KEY_REC);
    CHECK(count('D') == 0 && ui->v.del_armed, "REC after the timeout asks again");
    key(ui, UI_KEY_DOWN);
    CHECK(!ui->v.del_armed && ui->rl_sel == 25, "DOWN cancels the question and moves");
    key(ui, UI_KEY_REC); key(ui, UI_KEY_ESC);
    CHECK(!ui->v.del_armed && ui_screen(ui) == UI_SCREEN_RECORDINGS, "ESC first only cancels the question");
    key(ui, UI_KEY_REC); key(ui, UI_KEY_REC);
    CHECK(count('D') == 1 && count_kind_a('D', 25) == 1, "delete after a cancelled question");
    for (int i = 0; i < 20; i++) key(ui, UI_KEY_DOWN);
    key(ui, UI_KEY_REC); key(ui, UI_KEY_REC);
    CHECK(ui->nrecs == 37 && ui->rl_sel == 36, "deleting the last row moves the cursor up (%d, sel %d)", ui->nrecs, ui->rl_sel);

    /* play, pause, seek, stop */
    key(ui, UI_KEY_UP); key(ui, UI_KEY_UP);
    int sel = ui->rl_sel;
    clear_calls();
    key(ui, UI_KEY_OK);
    CHECK(count_kind_a('P', sel) == 1 && ui_screen(ui) == UI_SCREEN_PLAYER && ui->v.pl_bar, "OK plays, bar shown");
    st.playing = 1; st.play_seconds = 5; st.play_total_seconds = 100;
    adv(ui, 4100);
    CHECK(!ui->v.pl_bar, "bar gone after 4 s");
    tick(ui);
    ui_surface_t s = { surf_px, 1280, 720, 1280 };
    ui_draw(ui, &s);
    st.play_seconds = 9; adv(ui, 1000);
    CHECK(tick(ui) == 0, "a clean picture is not redrawn as time passes");
    int arg = -1;
    key(ui, UI_KEY_OK);
    CHECK(last_player(&arg) == UI_PLAYER_PAUSE && arg == 1 && ui->v.pl_bar && ui->v.pl_paused, "OK pauses");
    st.play_paused = 1;
    adv(ui, 6000);
    CHECK(ui->v.pl_bar, "the bar stays while paused");
    key(ui, UI_KEY_OK);
    CHECK(last_player(&arg) == UI_PLAYER_PAUSE && arg == 0, "OK resumes");
    st.play_paused = 0; tick(ui);
    key(ui, UI_KEY_LEFT);
    CHECK(last_player(&arg) == UI_PLAYER_SEEK && arg == -10, "LEFT seeks -10 s");
    key(ui, UI_KEY_RIGHT); key(ui, UI_KEY_RIGHT);
    CHECK(last_player(&arg) == UI_PLAYER_SEEK && arg == 10 && count('Y') == 5, "RIGHT seeks +10 s each time");
    key(ui, UI_KEY_UP);
    CHECK(last_player(&arg) == UI_PLAYER_SEEK && arg == 60, "UP seeks +60 s");
    key(ui, UI_KEY_DOWN);
    CHECK(last_player(&arg) == UI_PLAYER_SEEK && arg == -60, "DOWN seeks -60 s");
    int ny = count('Y');
    key(ui, UI_KEY_REC);
    CHECK(count('Y') == ny && count('A') == 0 && count('D') == 0, "REC does nothing while playing");
    /* no NO SIGNAL and no banner while playing */
    st.locked = 0; st.khz = 5800000;
    adv(ui, 3000);
    CHECK(!ui->v.nosig && !ui->v.banner, "no NO SIGNAL or banner while playing");
    key(ui, UI_KEY_ESC);
    CHECK(last_player(NULL) == UI_PLAYER_STOP && ui_screen(ui) == UI_SCREEN_RECORDINGS && ui->rl_sel == sel,
          "ESC stops, same row selected");
    st.playing = 0; tick(ui);
    CHECK(ui->v.nosig, "the live picture (no signal) is marked again on the list");
    st.locked = 1; st.khz = 5740000; tick(ui);

    /* end of file returns by itself, without a STOP */
    clear_calls();
    key(ui, UI_KEY_OK);
    st.playing = 0; tick(ui);
    CHECK(ui_screen(ui) == UI_SCREEN_PLAYER, "waits for the player to start");
    st.playing = 1; adv(ui, 500);
    st.playing = 0; tick(ui);
    CHECK(ui_screen(ui) == UI_SCREEN_RECORDINGS && last_player(NULL) == -1 && ui->rl_sel == sel, "end of file");
    /* a list change while playing is read when the list is back */
    key(ui, UI_KEY_OK);
    st.playing = 1; tick(ui);
    c0 = n_count_calls;
    st.rec_changed++; tick(ui);
    CHECK(n_count_calls == c0, "no list reads while playing");
    key(ui, UI_KEY_ESC);
    CHECK(n_count_calls == c0 + 1, "list re-read on return");
    st.playing = 0; tick(ui);
    /* the list is not read in live view either */
    key(ui, UI_KEY_ESC);
    CHECK(ui_screen(ui) == UI_SCREEN_MENU, "ESC to the menu");
    key(ui, UI_KEY_ESC); key(ui, UI_KEY_ESC);
    CHECK(ui_screen(ui) == UI_SCREEN_LIVE, "back in live view");
    c0 = n_count_calls;
    st.rec_changed++; adv(ui, 500);
    CHECK(n_count_calls == c0, "no list reads in live view");
    ui_free(ui);
}

/* ------------------------------------------------------------------ themes */

/* value of one pixel after filling `under` (0 = none) and then `top` over a transparent pixel */
static uint32_t composite(uint32_t under, uint32_t top)
{
    uint32_t px1 = 0;
    ui_surface_t s = { &px1, 1, 1, 1 };
    if (under) osd_fill(NULL, &s, 0, 0, 1, 1, under);
    if (top) osd_fill(NULL, &s, 0, 0, 1, 1, top);
    return px1;
}

/* every pixel value the default look produces from its solid colours */
static int palette_of(const ui_theme_t *t, uint32_t *out)
{
    const uint32_t cols[] = { t->ground, t->panel, t->sel, t->text, t->data, t->accent, t->quiet, t->dim,
                              t->cell, t->warn, t->bad, t->alarm, t->rec_dot, t->rec_text };
    int n = 0;
    for (unsigned i = 0; i < sizeof cols / sizeof cols[0]; i++) {
        out[n++] = composite(0, cols[i]);
        out[n++] = composite(t->panel, cols[i]);
        out[n++] = composite(t->ground, cols[i]);
    }
    return n;
}

static int count_palette(const uint32_t *px, int npx, const uint32_t *pal, int npal)
{
    int hits = 0;
    for (int i = 0; i < npx; i++) {
        if (!px[i]) continue;
        for (int k = 0; k < npal; k++)
            if (px[i] == pal[k]) { hits++; break; }
    }
    return hits;
}

static uint64_t render_hash_of(const char *name)
{
    for (int i = 0; i < nrenders; i++)
        if (!strcmp(renders[i].name, name)) return renders[i].hash;
    return 0;
}

static void test_themes(const char *dir)
{
    /* a clearly different look: charcoal and yellow (the design's "analog" palette), same font */
    ui_theme_t t2 = *ui_theme_default();
    t2.ground = 0xFF121214u; t2.panel = 0xF2121214u; t2.sel = 0xF7303036u; t2.text = 0xFFF2F2EEu;
    t2.data = 0xFFF2F2EEu; t2.accent = 0xFFF5C400u; t2.quiet = 0xFFA9A9B0u; t2.dim = 0x47A9A9B0u;
    t2.cell = 0x1AA9A9B0u; t2.warn = 0xFFFFB020u; t2.bad = 0xFFFF6B4Au; t2.alarm = 0xFFC0392Bu;
    t2.rec_dot = 0xFFE03030u; t2.rec_text = 0xFFFF8C8Cu;
    t2.accent_bar = 4;
    t2.product = "SkyView";
    t2.tagline = "Analog video receiver";

    uint32_t pal[64];
    int npal = palette_of(ui_theme_default(), pal);
    static const int pick[] = { 0, 2, 5, 6, 11, 16, 14, 20, 21, 22 };
    int w = 1280, h = 720;
    int def_hits = 0;
    for (unsigned i = 0; i < sizeof pick / sizeof pick[0]; i++) {
        ui_t *ui = fresh(NULL);
        scenes[pick[i]].fn(ui);
        tick(ui);
        ui_surface_t s = { surf_px, w, h, w };
        ui_draw(ui, &s);
        def_hits += count_palette(surf_px, w * h, pal, npal);
        ui_set_theme(ui, &t2);
        CHECK(tick(ui) == 1, "ui_set_theme asks for a redraw (%s)", scenes[pick[i]].name);
        char nm[80];
        snprintf(nm, sizeof nm, "theme2_%s", scenes[pick[i]].name);
        save_png(dir, ui, w, h, nm);
        nrenders--;                     /* not part of the default-look reference */
        int hits = count_palette(surf_px, w * h, pal, npal);
        CHECK(hits == 0, "%s: %d pixels in default-look colours", nm, hits);
        if (pick[i] == 6) {             /* channel panel: accent bar and plain panel */
            CHECK(surf_px[1 * w + 5] == composite(0, t2.accent) && surf_px[3 * w + 5] == composite(0, t2.accent),
                  "theme accent bar (4 px) %08x", surf_px[1 * w + 5]);
            CHECK(surf_px[4 * w + 5] == composite(0, t2.panel), "theme panel below the bar %08x", surf_px[4 * w + 5]);
            CHECK(surf_px[640 * w + 650] == composite(0, t2.panel), "theme panel %08x", surf_px[640 * w + 650]);
        }
        /* back to the default: identical to the default render of this scene */
        ui_set_theme(ui, NULL);
        CHECK(tick(ui) == 1, "ui_set_theme(NULL) asks for a redraw");
        ui_draw(ui, &s);
        snprintf(nm, sizeof nm, "%dx%d_%s", w, h, scenes[pick[i]].name);
        CHECK(surface_hash(surf_px, w, h) == render_hash_of(nm), "ui_set_theme(NULL) restores %s", nm);
        ui_free(ui);
    }
    CHECK(def_hits > 1000, "the palette check sees the default colours in default renders (%d)", def_hits);

    /* theme getters, string copies, fonts */
    ui_t *ui = fresh(NULL);
    CHECK(!memcmp(&ui_get_theme(ui)->ground, &ui_theme_default()->ground, 14 * sizeof(uint32_t)), "default theme in use");
    CHECK(!strcmp(ui_get_theme(ui)->product, "AnalogAscention"), "default product name");
    {
        char name[16] = "Temporary";
        ui_theme_t t3 = t2;
        t3.product = name;
        ui_set_theme(ui, &t3);
        strcpy(name, "XXXXXXXX");
        CHECK(!strcmp(ui_get_theme(ui)->product, "Temporary"), "product name copied");
    }
    sc_menu_picture_edit(ui);
    tick(ui);
    ui_surface_t s = { surf_px, w, h, w };
    /* an unreadable font falls back to the built-in face: the render equals the default one */
    {
        static const unsigned char junk[64] = "not a font";
        ui_theme_t t4 = *ui_theme_default();
        t4.font_regular = junk;
        t4.font_regular_size = (int)sizeof junk;
        ui_set_theme(ui, &t4);
        ui_draw(ui, &s);
        CHECK(ui_get_theme(ui)->font_regular == NULL, "bad font rejected");
        CHECK(surface_hash(surf_px, w, h) == render_hash_of("1280x720_12_menu_picture_edit"), "bad font: built-in face used");
        /* a real other font (the bold face as the regular one) changes the picture */
        t4.font_regular = chakra_bold_ttf;
        t4.font_regular_size = (int)sizeof chakra_bold_ttf;
        ui_set_theme(ui, &t4);
        ui_draw(ui, &s);
        CHECK(ui_get_theme(ui)->font_regular == chakra_bold_ttf, "own font accepted");
        CHECK(surface_hash(surf_px, w, h) != render_hash_of("1280x720_12_menu_picture_edit"), "own font changes the text");
        save_png(dir, ui, w, h, "theme_bold_as_regular_12_menu");
        nrenders--;
        ui_set_theme(ui, NULL);
        ui_draw(ui, &s);
        CHECK(surface_hash(surf_px, w, h) == render_hash_of("1280x720_12_menu_picture_edit"), "font restored by ui_set_theme(NULL)");
        /* the integrator's own copy of the same TTF renders exactly like the built-in one */
        t4.font_regular = chakra_semibold_ttf;
        t4.font_regular_size = (int)sizeof chakra_semibold_ttf;
        ui_set_theme(ui, &t4);
        ui_draw(ui, &s);
        CHECK(ui_get_theme(ui)->font_regular == chakra_semibold_ttf &&
              surface_hash(surf_px, w, h) == render_hash_of("1280x720_12_menu_picture_edit"), "same font from another buffer");
    }
    ui_free(ui);
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "usage: %s OUTDIR [REFERENCE_HASHES]\n", argv[0]);
        return 2;
    }
    const char *dir = argv[1];
    mkdir(dir, 0755);
    surf_px = malloc((size_t)1920 * 1080 * 4);
    rgb = malloc((size_t)1920 * 1080 * 3);

    printf("behaviour checks\n");
    test_behaviour(dir);
    printf("recordings checks\n");
    test_recordings();
    printf("follow-up checks\n");
    test_followups();
    printf("diagnostic capture checks\n");
    test_diag();
    printf("help line checks\n");
    test_help_fits();
    printf("display mode checks\n");
    test_display(dir);
    printf("HDMI test checks\n");
    test_hdmi_test();

    printf("renders and timing\n");
    static const int sizes[][2] = { { 1280, 720 }, { 1920, 1080 } };
    for (int si = 0; si < 2; si++) {
        int w = sizes[si][0], h = sizes[si][1];
        for (int i = 0; i < NSCENES; i++) {
            ui_t *ui = fresh(NULL);
            scenes[i].fn(ui);
            tick(ui);
            save_png(dir, ui, w, h, scenes[i].name);
            time_draw(ui, w, h, scenes[i].name);
            ui_free(ui);
        }
    }

    /* glyph cache over a whole session: every screen drawn through one cache, twice; the second
     * round must find everything cached (no flush, no growth) */
    for (int si = 0; si < 2; si++) {
        int w = sizes[si][0], h = sizes[si][1];
        osd_t *shared = osd_new();
        int g1 = 0, b1 = 0, f1 = 0, g2, b2, f2;
        for (int round = 0; round < 2; round++) {
            for (int i = 0; i < NSCENES; i++) {
                ui_t *ui = fresh(NULL);
                osd_free(ui->osd);
                ui->osd = shared;
                scenes[i].fn(ui);
                tick(ui);
                ui_surface_t s = { surf_px, w, h, w };
                ui_draw(ui, &s);
                ui->osd = NULL;
                ui_free(ui);
            }
            if (round == 0) osd_cache_stats(shared, &g1, &b1, &f1);
        }
        osd_cache_stats(shared, &g2, &b2, &f2);
        printf("  glyph cache %dx%d: %d glyphs, %d KiB of bitmap blocks, %d flushes\n", w, h, g2, b2 / 1024, f2);
        CHECK(f2 == 0 && g1 == g2 && b1 == b2, "glyph cache stable over a session (%dx%d)", w, h);
        osd_free(shared);
    }

    /* another screen size: renders only (16:9.6; the picture is still 4:3 and centred) */
    static const int odd[] = { 2, 6, 11, 22 };   /* (12_menu_picture_edit, 21_search_running) */
    for (unsigned i = 0; i < sizeof odd / sizeof odd[0]; i++) {
        ui_t *ui = fresh(NULL);
        scenes[odd[i]].fn(ui);
        tick(ui);
        save_png(dir, ui, 1024, 600, scenes[odd[i]].name);
        ui_free(ui);
    }

    printf("themes\n");
    test_themes(dir);

    /* the default-look renders must match the reference hashes pixel for pixel */
    {
        char path[512];
        snprintf(path, sizeof path, "%s/render_hashes.txt", dir);
        FILE *f = fopen(path, "w");
        for (int i = 0; f && i < nrenders; i++) fprintf(f, "%s %016llx\n", renders[i].name, (unsigned long long)renders[i].hash);
        if (f) fclose(f);
        if (argc >= 3) {
            FILE *r = fopen(argv[2], "r");
            int matched = 0, total = 0;
            char nm[64];
            unsigned long long hv;
            CHECK(r != NULL, "reference hashes %s missing", argv[2]);
            while (r && fscanf(r, "%63s %llx", nm, &hv) == 2) {
                total++;
                int found = 0;
                for (int i = 0; i < nrenders; i++)
                    if (!strcmp(renders[i].name, nm)) {
                        found = 1;
                        CHECK(renders[i].hash == hv, "render %s differs from the reference", nm);
                        matched += renders[i].hash == hv;
                    }
                CHECK(found, "render %s not produced", nm);
            }
            if (r) fclose(r);
            printf("  default look: %d of %d renders pixel-identical to %s\n", matched, total, argv[2]);
            CHECK(total == nrenders, "reference has %d renders, this run %d", total, nrenders);
        }
    }

    printf("%d checks, %d failed\n", checks, failures);
    free(surf_px);
    free(rgb);
    return failures ? 1 : 0;
}
