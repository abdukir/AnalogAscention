// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
/* AnalogAscention UI: drawing of every screen. Layout numbers are the design's (1280x720 artboards,
 * *.dc.html), in "design units"; everything is scaled by s = screen height / 720. */
#include "ui_internal.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Every colour and shape number comes from the theme (ui_theme_t); these read it through the
 * drawing context `c` that every drawing function has. */
#define C_GROUND  (c->th->ground)
#define C_PANEL   (c->th->panel)
#define C_SEL     (c->th->sel)
#define C_TEXT    (c->th->text)
#define C_DATA    (c->th->data)
#define C_ACCENT  (c->th->accent)
#define C_QUIET   (c->th->quiet)
#define C_DIM     (c->th->dim)
#define C_CELL    (c->th->cell)
#define C_WARN    (c->th->warn)
#define C_RED     (c->th->bad)
#define C_RECDOT  (c->th->rec_dot)
#define C_RECTXT  (c->th->rec_text)
#define C_NOSIG   (c->th->alarm)
#define BAR       (c->th->accent_bar)
#define OUTLINE   (c->th->outline)
#define BORDER    (c->th->border)

/* LOOK A ("fpvos"), the look of the approved design */
static const ui_theme_t theme_fpvos = {
    .ground   = 0xFF062033u,
    .panel    = 0xF0062033u,   /* rgba(6,32,51,0.94) */
    .sel      = 0xF50C3A5Cu,   /* rgba(12,58,92,0.96) */
    .text     = 0xFFFFFFFFu,
    .data     = 0xFF00E6FFu,
    .accent   = 0xFFB3FF00u,
    .quiet    = 0xFF9DB0C4u,
    .dim      = 0x479DB0C4u,   /* rgba(157,176,196,0.28) */
    .cell     = 0x1A9DB0C4u,   /* rgba(157,176,196,0.10) */
    .warn     = 0xFFF2C94Du,
    .bad      = 0xFFFF5247u,
    .alarm    = 0xFFD4281Eu,
    .rec_dot  = 0xFFF22626u,
    .rec_text = 0xFFFF7A7Au,
    .font_regular = NULL, .font_regular_size = 0,
    .font_bold = NULL, .font_bold_size = 0,
    .accent_bar = 3, .outline = 3, .border = 2,
    .product = NULL, .product_title = NULL, .tagline = NULL,
};

#define DEF_PRODUCT "AnalogAscention"
#define DEF_TITLE   "Analog\nAscention"
#define DEF_TAGLINE "Analog 5.8 GHz receiver for the Ascent VRX Pro"

const ui_theme_t *ui_theme_default(void) { return &theme_fpvos; }

const ui_theme_t *ui_get_theme(const ui_t *ui) { return &ui->theme; }

static void copy_str(char *dst, size_t n, const char *src, const char *def)
{
    snprintf(dst, n, "%s", src ? src : def);
}

void ui_set_theme(ui_t *ui, const ui_theme_t *theme)
{
    if (!theme) theme = &theme_fpvos;
    ui->theme = *theme;
    copy_str(ui->th_product, sizeof ui->th_product, theme->product, DEF_PRODUCT);
    copy_str(ui->th_title, sizeof ui->th_title, theme->product_title ? theme->product_title : theme->product, DEF_TITLE);
    copy_str(ui->th_tagline, sizeof ui->th_tagline, theme->tagline, DEF_TAGLINE);
    size_t i;
    for (i = 0; ui->th_product[i] && i + 1 < sizeof ui->th_product_uc; i++) {
        char ch = ui->th_product[i];
        ui->th_product_uc[i] = (ch >= 'a' && ch <= 'z') ? (char)(ch - 'a' + 'A') : ch;
    }
    ui->th_product_uc[i] = 0;
    ui->theme.product = ui->th_product;
    ui->theme.product_title = ui->th_title;
    ui->theme.tagline = ui->th_tagline;
    if (ui->theme.accent_bar < 0) ui->theme.accent_bar = 0;
    if (ui->theme.outline < 1) ui->theme.outline = 1;
    if (ui->theme.border < 1) ui->theme.border = 1;
    if (osd_set_font(ui->osd, OSD_SEMIBOLD, theme->font_regular, theme->font_regular_size) != 0) {
        ui->theme.font_regular = NULL;
        ui->theme.font_regular_size = 0;
    }
    if (osd_set_font(ui->osd, OSD_BOLD, theme->font_bold, theme->font_bold_size) != 0) {
        ui->theme.font_bold = NULL;
        ui->theme.font_bold_size = 0;
    }
    ui->dirty = 1;
}

#define SB OSD_SEMIBOLD
#define BD OSD_BOLD

typedef struct {
    ui_t *ui;
    osd_t *o;
    ui_surface_t *d;
    float s;        /* pixels per design unit */
    float W;        /* screen width in design units */
    float PL, PR;   /* picture left/right edge (4:3, centred) */
    const ui_view_t *v;
    const ui_theme_t *th;
} dc_t;

/* ------------------------------------------------------------------ primitives in design units */

static int px(const dc_t *c, float x) { return (int)lrintf(x * c->s); }

static void fill(dc_t *c, float x, float y, float w, float h, uint32_t col)
{
    int x0 = px(c, x), y0 = px(c, y), x1 = px(c, x + w), y1 = px(c, y + h);
    osd_fill(c->o, c->d, x0, y0, x1 - x0, y1 - y0, col);
}

static void frame(dc_t *c, float x, float y, float w, float h, float t, uint32_t col)
{
    int x0 = px(c, x), y0 = px(c, y), x1 = px(c, x + w), y1 = px(c, y + h);
    int tt = (int)lrintf(t * c->s);
    if (tt < 1) tt = 1;
    osd_frame(c->o, c->d, x0, y0, x1 - x0, y1 - y0, tt, col);
}

static float tw(dc_t *c, int f, float size, float ls, const char *str)
{
    return osd_text_width(c->o, f, size * c->s, ls * c->s, str) / c->s;
}

/* draw text with its left edge at x and baseline at y; returns the right edge */
static float text(dc_t *c, int f, float size, float ls, float x, float y, uint32_t col, const char *str)
{
    return osd_text(c->o, c->d, f, size * c->s, ls * c->s, x * c->s, y * c->s, col, str) / c->s;
}

static float text_r(dc_t *c, int f, float size, float ls, float xr, float y, uint32_t col, const char *str)
{
    float w = tw(c, f, size, ls, str);
    text(c, f, size, ls, xr - w, y, col, str);
    return xr - w;
}

static void text_c(dc_t *c, int f, float size, float ls, float xc, float y, uint32_t col, const char *str)
{
    text(c, f, size, ls, xc - tw(c, f, size, ls, str) / 2, y, col, str);
}

/* Text that must stay inside maxw: first drops the letter spacing, then shrinks the size.
 * align: 0 left, 1 centre, 2 right (x is then the left edge, centre, or right edge). Returns the width used. */
static float text_fit(dc_t *c, int f, float size, float ls, float x, float y, float maxw, int align, uint32_t col, const char *str)
{
    float w = tw(c, f, size, ls, str);
    if (w > maxw && ls > 0) {
        ls = 0;
        w = tw(c, f, size, ls, str);
    }
    if (w > maxw) {
        size = size * maxw / w;
        w = tw(c, f, size, ls, str);
    }
    if (align == 1) x -= w / 2;
    else if (align == 2) x -= w;
    text(c, f, size, ls, x, y, col, str);
    return w;
}

/* baseline of a line box of font size `size`, line-height lh (em, 1.3 = normal), whose top is at y */
static float base_top(float y, float size, float lh) { return y + (lh - 1.3f) * size / 2 + OSD_ASC * size; }
/* baseline of a normal line centred on y */
static float base_mid(float y, float size) { return y + (OSD_ASC - 0.65f) * size; }

/* key chip: white box with dark bold text, e.g. "OK"; returns the right edge */
static float chip(dc_t *c, float x, float ymid, float size, float padx, float pady, const char *label, uint32_t bg, uint32_t fg)
{
    float w = tw(c, BD, size, 0, label) + 2 * padx;
    float h = 1.3f * size + 2 * pady;
    fill(c, x, ymid - h / 2, w, h, bg);
    text(c, BD, size, 0, x + padx, base_mid(ymid, size), fg, label);
    return x + w;
}

static float chip_w(dc_t *c, float size, float padx, const char *label) { return tw(c, BD, size, 0, label) + 2 * padx; }

/* "OK" chip + quiet word, as in the footers; returns the right edge */
static float hint(dc_t *c, float x, float ymid, float size, float padx, float pady, float gap, const char *key, const char *what, float ls)
{
    x = chip(c, x, ymid, size, padx, pady, key, C_TEXT, C_GROUND);
    return text(c, SB, size, ls, x + gap, base_mid(ymid, size), C_QUIET, what);
}

static float hint_w(dc_t *c, float size, float padx, float gap, const char *key, const char *what, float ls)
{
    return chip_w(c, size, padx, key) + gap + tw(c, SB, size, ls, what);
}

static void fmt_time(char *buf, int n, int secs)
{
    if (secs < 0) secs = 0;
    if (secs >= 3600) snprintf(buf, (size_t)n, "%d:%02d:%02d", secs / 3600, secs / 60 % 60, secs % 60);
    else snprintf(buf, (size_t)n, "%d:%02d", secs / 60, secs % 60);
}

static void fmt_rec(char *buf, int n, int secs)
{
    if (secs < 0) secs = 0;
    if (secs >= 3600) snprintf(buf, (size_t)n, "REC %d:%02d:%02d", secs / 3600, secs / 60 % 60, secs % 60);
    else snprintf(buf, (size_t)n, "REC %02d:%02d", secs / 60, secs % 60);
}

static int mhz_of(int khz) { return (khz + 500) / 1000; }

/* signal bars: 10 segments of 16x14, gap 4; segment i lit from 6 + 3*(i+1) dB */
static void bars(dc_t *c, float x, float y, int cn)
{
    int n = (cn - 6) / 3;
    if (cn < 6) n = 0;
    if (n > 10) n = 10;
    for (int i = 0; i < 10; i++) {
        uint32_t col = i < n ? C_ACCENT : C_DIM;
        if (n == 0 && i == 0) col = C_RED;
        fill(c, x + i * 20, y, 16, 14, col);
    }
}

/* ------------------------------------------------------------------ live view: banner */

static void draw_banner(dc_t *c)
{
    const ui_view_t *v = c->v;
    ui_t *ui = c->ui;
    int nosig = v->nosig;
    int readout = ui->val[UI_SET_READOUT];         /* 0 bars, 1 dB, 2 both */
    int show_bars = readout != 1, show_db = readout != 0;
    char buf[64], id[16];

    float x0 = c->PL + 24, w = 912, bottom = 720 - 28;
    float fs_big = 64;

    /* content height: the tallest item of the row (the items are centred on it) */
    int b, ch;
    int on_table = ui_cur_channel(ui, v->khz, &b, &ch);
    float sig_h = show_bars ? (show_db ? 47 : 14) : 26;
    float chan_h = nosig ? 0 : (on_table ? 90.5f : 51.5f);
    float right_h = (v->rec && !nosig) ? 57.5f : 23.5f;
    float content_h = chan_h;
    if (sig_h > content_h) content_h = sig_h;
    if (!nosig && 34.8f > content_h) content_h = 34.8f;
    if (right_h > content_h) content_h = right_h;
    if (nosig && v->rec && 26 > content_h) content_h = 26;
    float h = 3 + 14 + content_h + 16;
    float y0 = bottom - h;
    fill(c, x0, y0, w, h, C_PANEL);
    fill(c, x0, y0, w, BAR, C_ACCENT);
    float top = y0 + 3 + 14, mid = top + content_h / 2;
    float x = x0 + 24;

    if (!nosig) {
        /* channel block: big id baseline-aligned with the band name, frequency below */
        float ctop = mid - chan_h / 2;
        float bl = ctop + 0.842f * fs_big;           /* line-height 1 */
        if (on_table) {
            snprintf(id, sizeof id, "%c%d", ui_band_letter(b), ch + 1);
            x = text(c, SB, fs_big, 0, x, bl, C_TEXT, id) + 12;
        } else {
            bl = ctop + OSD_ASC * 15;
        }
        const char *name = on_table ? ui_band_name(b) : "MANUAL";
        float cx = x;
        float w1 = tw(c, SB, 15, 2, name);
        text(c, SB, 15, 2, cx, bl, C_QUIET, name);
        float fbl = bl - OSD_ASC * 15 + 19.5f + 2 + 0.842f * 30;
        snprintf(buf, sizeof buf, "%d", mhz_of(v->khz));
        float e = text(c, SB, 30, 0, cx, fbl, C_DATA, buf);
        e = text(c, SB, 15, 0, e + 6, fbl, C_QUIET, "MHz");
        x = (e - cx > w1 ? e : cx + w1) + 28;
    }

    /* signal block */
    {
        float sy = mid - sig_h / 2;
        float e = x;
        if (show_db) {
            float bl = sy + 19.84f;
            float t = text(c, SB, 15, 2, x, bl, C_QUIET, "SIGNAL");
            snprintf(buf, sizeof buf, "%d dB", v->cn);
            e = text(c, SB, 20, 0, t + 10, bl, C_TEXT, buf);
        }
        if (show_bars) {
            float by = show_db ? sy + 26 + 7 : sy;
            bars(c, x, by, v->cn);
            if (x + 196 > e) e = x + 196;
        }
        x = e + 28;
    }

    if (!nosig) {
        /* tags */
        const char *tags[3];
        char asp[16];
        set_label(UI_SET_ASPECT, ui->val[UI_SET_ASPECT], asp, sizeof asp);
        tags[0] = v->pal ? "PAL" : "NTSC";
        tags[1] = v->antenna ? "ANT B" : "ANT A";
        tags[2] = asp;
        float th = 2 + 5 + 1.3f * 16 + 5 + 2;
        for (int i = 0; i < 3; i++) {
            float tw0 = tw(c, SB, 16, 1, tags[i]);
            float bw = 2 + 10 + tw0 + 1 + 10 + 2;     /* CSS keeps the trailing letter spacing */
            frame(c, x, mid - th / 2, bw, th, BORDER, C_QUIET);
            text(c, SB, 16, 1, x + 12, base_mid(mid, 16), C_TEXT, tags[i]);
            x += bw + 8;
        }
        x += 20;
    } else if (v->rec) {
        /* recording continues while the signal is lost */
        fmt_rec(buf, sizeof buf, v->rec_secs);
        fill(c, x, mid - 7, 14, 14, C_RECDOT);
        float e = text(c, SB, 20, 0, x + 22, base_mid(mid, 20), C_RECTXT, buf);
        text(c, SB, 15, 1, e + 8, base_mid(mid, 15), C_QUIET,
             ui->val[UI_SET_DVR_ON_LOSS] ? "PAUSED" : "KEEPS RECORDING");
    }

    /* right block: REC and the OK hint */
    float xr = x0 + w - 24;
    const char *what = nosig ? "CHANNELS \xC2\xB7 SEARCH" : "CHANNELS \xC2\xB7 MENU";
    float hw = hint_w(c, 15, 9, 8, "OK", what, 1);
    if (v->rec && !nosig) {
        float ry = mid - 57.5f / 2;
        fmt_rec(buf, sizeof buf, v->rec_secs);
        float rw = tw(c, SB, 20, 0, buf);
        text(c, SB, 20, 0, xr - rw, ry + OSD_ASC * 20, C_RECTXT, buf);
        fill(c, xr - rw - 8 - 14, ry + 13 - 7, 14, 14, C_RECDOT);
        hint(c, xr - hw, ry + 26 + 8 + 23.5f / 2, 15, 9, 2, 8, "OK", what, 1);
    } else {
        hint(c, xr - hw, mid, 15, 9, 2, 8, "OK", what, 1);
    }
}

/* ------------------------------------------------------------------ NO SIGNAL marker */

static void draw_nosig(dc_t *c, float fx0, float fx1)
{
    const ui_view_t *v = c->v;
    char buf[32], id[16];
    float w = fx1 - fx0 - 48;
    if (w > 480) w = 480;
    float x0 = (fx0 + fx1) / 2 - w / 2, y0 = 36;
    fill(c, x0, y0, w, 59, C_NOSIG);
    fmt_time(buf, sizeof buf, v->nosig_secs);
    float tr = text_r(c, SB, 22, 0, x0 + w - 18, base_mid(y0 + 29.5f, 22), C_TEXT, buf);
    text_fit(c, BD, 30, 3, x0 + 18, y0 + 10 + OSD_ASC * 30, tr - 12 - (x0 + 18), 0, C_TEXT, "NO SIGNAL");
    float y1 = y0 + 59, h1 = 10 + 33.8f + 12;
    fill(c, x0, y1, w, h1, C_PANEL);
    float bl = y1 + 10 + OSD_ASC * 26;
    int b, ch;
    float x = x0 + 18;
    if (ui_cur_channel(c->ui, v->khz, &b, &ch)) {
        snprintf(id, sizeof id, "%c%d", ui_band_letter(b), ch + 1);
        x = text(c, SB, 26, 0, x, bl, C_TEXT, id) + 12;
    }
    snprintf(buf, sizeof buf, "%d MHz", mhz_of(v->khz));
    x = text(c, SB, 20, 0, x, bl, C_DATA, buf) + 12;
    text_fit(c, SB, 15, 1, x0 + w - 18, bl, x0 + w - 18 - x, 2, C_QUIET, "WAITING FOR PICTURE");
}

/* ------------------------------------------------------------------ channel panel */

#define PANEL_W 664.0f

static void draw_channels(dc_t *c)
{
    ui_t *ui = c->ui;
    const ui_view_t *v = c->v;
    int right = ui->val[UI_SET_MENU_SIDE] == 1;
    float p0 = right ? c->W - PANEL_W : 0;
    char buf[64], id[16];
    fill(c, p0, 0, PANEL_W, 720, C_PANEL);
    fill(c, p0, 0, PANEL_W, BAR, C_ACCENT);

    /* header */
    float bl = 3 + 18 + OSD_ASC * 26;
    float x = text(c, BD, 26, 2, p0 + 24, bl, C_TEXT, "CHANNELS") + 14;
    x = text(c, SB, 17, 0, x, bl, C_QUIET, "NOW") + 14;
    int tb = -1, tc = -1;
    int on_table = ui_cur_channel(ui, v->khz, &tb, &tc);
    if (on_table) snprintf(buf, sizeof buf, "%c%d \xC2\xB7 %d MHz", ui_band_letter(tb), tc + 1, mhz_of(v->khz));
    else snprintf(buf, sizeof buf, "%d MHz", mhz_of(v->khz));
    text(c, SB, 22, 0, x, bl, C_DATA, buf);
    float xr = p0 + PANEL_W - 24;
    if (v->rec) {
        fmt_rec(buf, sizeof buf, v->rec_secs);
        float l = text_r(c, SB, 17, 0, xr, bl, C_RECTXT, buf);
        fill(c, l - 8 - 12, bl - 12, 12, 12, C_RECDOT);
    } else {
        text_r(c, SB, 17, 0, xr, bl, C_QUIET, "88 CH");
    }

    /* grid */
    float gx = p0 + 24, gy = 66.8f;
    for (int i = 0; i < 8; i++) {
        snprintf(buf, sizeof buf, "%d", i + 1);
        text_c(c, SB, 14, 1, gx + 104 + 3 + i * 64 + 30.5f, base_top(gy, 14, 1.3f), C_QUIET, buf);
    }
    for (int r = 0; r < UI_BANDS; r++) {
        float ry = 88 + r * 43;
        int cur_row = ui->pc_row == r;
        float lb = ry + 9 + OSD_ASC * 20;
        snprintf(buf, sizeof buf, "%c", ui_band_letter(r));
        text(c, SB, 20, 0, gx, lb, cur_row ? C_ACCENT : C_TEXT, buf);
        text_fit(c, SB, 13, 1, gx + 34, lb, 104 - 34 - 2, 0, C_QUIET, ui_band_name(r));
        for (int k = 0; k < 8; k++) {
            float cx = gx + 107 + k * 64;
            int is_cur = cur_row && ui->pc_col == k;
            int tuned = on_table && tb == r && tc == k;
            fill(c, cx, ry, 61, 40, is_cur ? C_SEL : C_CELL);
            if (is_cur) frame(c, cx, ry, 61, 40, OUTLINE, C_ACCENT);
            snprintf(buf, sizeof buf, "%d", ui_channel_khz(r, k) / 1000);
            text_c(c, SB, 15, 0, cx + 30.5f, base_mid(ry + 20, 15), tuned ? C_DATA : C_TEXT, buf);
            int lvl = ui->levels[r * 8 + k];
            if (lvl >= 20) fill(c, cx + 6, ry + 31, 61 * (lvl > 100 ? 100 : lvl) / 100.0f, 4, C_ACCENT);
            if (tuned) fill(c, cx + 61 - 5 - 8, ry + 5, 8, 8, C_DATA);
        }
    }

    /* buttons */
    float by = 558 + 16, bw = (616 - 20) / 3.0f;
    for (int i = 0; i < 3; i++) {
        float bx = gx + i * (bw + 10);
        int foc = ui->pc_row == 11 && ui->pc_btn == i;
        uint32_t tc_ = C_TEXT;
        const char *label;
        if (i == 0) label = "AUTO SEARCH";
        else if (i == 1) {
            if (ui->freq_edit) {
                snprintf(buf, sizeof buf, "SET %d MHz", ui->freq_edit_mhz);
                tc_ = C_ACCENT;
            } else {
                snprintf(buf, sizeof buf, "FREQUENCY %d MHz", mhz_of(v->khz));
            }
            label = buf;
        } else label = "MENU";
        if (foc) {
            fill(c, bx, by, bw, 44, C_SEL);
            frame(c, bx, by, bw, 44, OUTLINE, C_ACCENT);
        } else {
            frame(c, bx, by, bw, 44, BORDER, C_QUIET);
        }
        text_fit(c, (ui->freq_edit && i == 1) ? BD : SB, 17, 1, bx + bw / 2, base_mid(by + 22, 17), bw - 20, 1, tc_, label);
    }

    /* footer hints */
    float fm = 720 - 16 - 21.5f / 2;
    x = gx;
    if (ui->freq_edit) {
        x = hint(c, x, fm, 15, 7, 1, 7, "UP / DOWN", "1 MHz", 0) + 18;
        x = hint(c, x, fm, 15, 7, 1, 7, "LEFT / RIGHT", "10 MHz", 0) + 18;
        x = hint(c, x, fm, 15, 7, 1, 7, "OK", "TUNE", 0) + 18;
        hint(c, x, fm, 15, 7, 1, 7, "ESC", "BACK", 0);
    } else {
        x = hint(c, x, fm, 15, 7, 1, 7, "ARROWS", "MOVE", 0) + 18;
        x = hint(c, x, fm, 15, 7, 1, 7, "OK", ui->pc_row < 11 ? "TUNE" : "SELECT", 0) + 18;
        x = hint(c, x, fm, 15, 7, 1, 7, "ESC", "CLOSE", 0) + 18;
        const char *found = "FOUND IN LAST SEARCH";
        float lw = 8 + 7 + tw(c, SB, 15, 0, "TUNED") + 10 + 22 + 7 + tw(c, SB, 15, 0, found);
        if (x + lw > xr) {
            found = "LAST SEARCH";
            lw = 8 + 7 + tw(c, SB, 15, 0, "TUNED") + 10 + 22 + 7 + tw(c, SB, 15, 0, found);
        }
        float lx = xr - lw;
        fill(c, lx, fm - 4, 8, 8, C_DATA);
        lx = text(c, SB, 15, 0, lx + 15, base_mid(fm, 15), C_QUIET, "TUNED") + 10;
        fill(c, lx, fm - 2, 22, 4, C_ACCENT);
        text(c, SB, 15, 0, lx + 29, base_mid(fm, 15), C_QUIET, found);
    }

    /* cursor box, in the free part of the picture */
    float bx0 = right ? c->PL + 24 : p0 + PANEL_W + 24;
    float bx1 = right ? p0 - 24 : c->PR - 24;
    float bh = 12 + 39 + 12, byy = 720 - 28 - bh;
    if (bx1 - bx0 > 200) {
        fill(c, bx0, byy, bx1 - bx0, bh, C_PANEL);
        float cbl = byy + 12 + OSD_ASC * 30;
        float cx = text(c, SB, 15, 2, bx0 + 18, cbl, C_QUIET, "CURSOR") + 12;
        const char *big, *dat = NULL, *rt;
        char dbuf[32];
        if (ui->pc_row < 11) {
            snprintf(id, sizeof id, "%c%d", ui_band_letter(ui->pc_row), ui->pc_col + 1);
            big = id;
            snprintf(dbuf, sizeof dbuf, "%d MHz", ui_channel_khz(ui->pc_row, ui->pc_col) / 1000);
            dat = dbuf;
            rt = ui_band_name(ui->pc_row);
        } else if (ui->pc_btn == 0) {
            big = "SEARCH";
            dat = ui->val[UI_SET_SEARCH_BANDS] ? "48 CH" : "88 CH";
            rt = "OK: START";
        } else if (ui->pc_btn == 1) {
            big = "FREQ";
            snprintf(dbuf, sizeof dbuf, "%d MHz", ui->freq_edit ? ui->freq_edit_mhz : mhz_of(v->khz));
            dat = dbuf;
            rt = ui->freq_edit ? "OK: TUNE" : "OK: EDIT";
        } else {
            big = "MENU";
            rt = "OK: OPEN";
        }
        cx = text(c, SB, 30, 0, cx, cbl, C_TEXT, big) + 12;
        if (dat) cx = text(c, SB, 22, 0, cx, cbl, C_DATA, dat) + 12;
        text_fit(c, SB, 15, 0, bx1 - 18, cbl, bx1 - 18 - cx, 2, C_QUIET, rt);
    }
}

/* ------------------------------------------------------------------ menu */

#define MENU_W 488.0f

static const char *aspect_help(int v)
{
    switch (v) {
    case 1:  return "16:9 stretches the picture to fill the screen.";
    case 2:  return "ZOOM fills the screen and cuts off the top and bottom of the picture.";
    default: return "4:3 shows the camera picture undistorted with bars at the sides.";
    }
}

/* value text and colour of a row (not in edit mode) */
static void row_value(dc_t *c, const ui_row_t *r, char *buf, int n, uint32_t *col, int *quiet_style)
{
    ui_t *ui = c->ui;
    const ui_view_t *v = c->v;
    int b, ch;
    *col = C_DATA;
    *quiet_style = 0;
    buf[0] = 0;
    switch (r->kind) {
    case ROW_SET:
        set_label(r->id, ui->val[r->id], buf, n);
        break;
    case ROW_BAND:
        if (ui_cur_channel(ui, ui->val[UI_SET_FREQ_MHZ] * 1000, &b, &ch))
            snprintf(buf, (size_t)n, "%c \xC2\xB7 %s", ui_band_letter(b), ui_band_name(b));
        else snprintf(buf, (size_t)n, "-");
        break;
    case ROW_CHAN:
        if (ui_cur_channel(ui, ui->val[UI_SET_FREQ_MHZ] * 1000, &b, &ch)) snprintf(buf, (size_t)n, "%d", ch + 1);
        else snprintf(buf, (size_t)n, "-");
        break;
    case ROW_FREQ:
        snprintf(buf, (size_t)n, "%d MHz", ui->val[UI_SET_FREQ_MHZ]);
        break;
    case ROW_ACTION:
        *col = C_QUIET;
        *quiet_style = 1;
        switch (r->id) {
        case ACT_SEARCH: snprintf(buf, (size_t)n, "OK: START"); break;
        case ACT_RESET:  snprintf(buf, (size_t)n, "OK: RESET"); break;
        case ACT_SLOT_SAVE: if (v->slot_msg == 1) { snprintf(buf, (size_t)n, "SAVED TO %d", ui->val[UI_SET_PIC_SLOT]); *col = C_DATA; } else snprintf(buf, (size_t)n, "OK: SAVE"); break;
        case ACT_SLOT_LOAD:
            if (v->slot_msg == 2) { snprintf(buf, (size_t)n, "LOADED %d", ui->val[UI_SET_PIC_SLOT]); *col = C_DATA; }
            else if (v->slot_msg == 3) { snprintf(buf, (size_t)n, "SLOT %d IS EMPTY", ui->val[UI_SET_PIC_SLOT]); *col = C_WARN; }
            else snprintf(buf, (size_t)n, "OK: LOAD");
            break;
        case ACT_GOGGLE: if (v->slot_msg == 4) { snprintf(buf, (size_t)n, "SET"); *col = C_DATA; } else snprintf(buf, (size_t)n, "OK: SET"); break;
        case ACT_RECORD: snprintf(buf, (size_t)n, v->rec ? "OK: STOP" : "OK: START"); break;
        case ACT_DETAILS: snprintf(buf, (size_t)n, ui->details ? "OK: HIDE" : "OK: SHOW"); break;
        case ACT_HDMI_TEST:
            if (v->ht_msg == 1) { snprintf(buf, (size_t)n, "KEPT"); *col = C_DATA; }
            else if (v->ht_msg == 2) { snprintf(buf, (size_t)n, "NONE KEPT"); *col = C_WARN; }
            else if (v->ht_msg == 3) { snprintf(buf, (size_t)n, "NO MODES"); *col = C_WARN; }
            else snprintf(buf, (size_t)n, "OK: START");
            break;
        case ACT_RECORDINGS:
            if (ui->rec_n < 0) snprintf(buf, (size_t)n, "OK: OPEN");
            else snprintf(buf, (size_t)n, "%d FILE%s \xC2\xB7 OK: OPEN", ui->rec_n, ui->rec_n == 1 ? "" : "S");
            break;
        case ACT_BACK_HD:
            if (v->hd_armed) { snprintf(buf, (size_t)n, "PRESS OK AGAIN"); *col = C_WARN; }
            else snprintf(buf, (size_t)n, "OK: SWITCH");
            break;
        case ACT_DIAG:
            switch (v->diag) {
            case 1:  snprintf(buf, (size_t)n, "CAPTURING"); *col = C_WARN; break;
            case 2:  snprintf(buf, (size_t)n, "WRITING"); *col = C_WARN; break;
            case 3:  snprintf(buf, (size_t)n, "SAVED \xC2\xB7 OK: AGAIN"); break;
            case -1: snprintf(buf, (size_t)n, "FAILED \xC2\xB7 OK: AGAIN"); *col = C_WARN; break;
            default: snprintf(buf, (size_t)n, "OK: SAVE"); break;
            }
            break;
        }
        break;
    case ROW_RES:
    case ROW_RATE: {
        int w, h, m;
        char t[32];
        out_effective(ui, &w, &h, &m);
        if (r->kind == ROW_RES) {
            out_res_label(w, h, buf, n);
            if (!w && v->out_w > 0) {                /* AUTO · what it is now */
                out_res_label(v->out_w, v->out_h, t, sizeof t);
                snprintf(buf, (size_t)n, "AUTO \xC2\xB7 %s", t);
            }
        } else {
            out_rate_label(m, buf, n);
            if (!m && v->out_mhz > 0) {
                out_rate_label(v->out_mhz, t, sizeof t);
                snprintf(buf, (size_t)n, "AUTO \xC2\xB7 %s", t);
            }
        }
        break;
    }
    case ROW_INFO:
        switch (r->id) {
        case INFO_FORMAT: snprintf(buf, (size_t)n, "H.264 MP4"); break;
        case INFO_SPACE:
            if (v->dvr_free_mb <= 0) snprintf(buf, (size_t)n, "NO CARD");
            else if (v->dvr_free_mb >= 1024) snprintf(buf, (size_t)n, "%.1f GB", v->dvr_free_mb / 1024.0);
            else snprintf(buf, (size_t)n, "%d MB", v->dvr_free_mb);
            break;
        case INFO_ABOUT: snprintf(buf, (size_t)n, "%s", v->version[0] ? v->version : "-"); break;
        case INFO_IMAGE: snprintf(buf, (size_t)n, "%s", v->radio_image[0] ? v->radio_image : "-"); break;
        case INFO_SCREEN: snprintf(buf, (size_t)n, "%s", v->screen_name[0] ? v->screen_name : "-"); break;
        case INFO_TEMP:
            if (v->radio_temp_c) snprintf(buf, (size_t)n, "%d \xC2\xB0" "C, radio %d \xC2\xB0" "C", v->temp_c, v->radio_temp_c);
            else snprintf(buf, (size_t)n, "%d \xC2\xB0" "C", v->temp_c);
            break;
        }
        break;
    }
}

/* neighbouring values for the edit row: above (UP) and below (DOWN); "" when none */
static void edit_neighbours(dc_t *c, const ui_row_t *r, char *cur, char *up, char *dn, int n)
{
    ui_t *ui = c->ui;
    up[0] = dn[0] = 0;
    if (r->kind == ROW_SET) {
        int v = ui->val[r->id];
        int a = set_step(r->id, v, 1), d = set_step(r->id, v, 0);
        set_label(r->id, v, cur, n);
        if (a != v) set_label(r->id, a, up, n);
        if (d != v && d != a) set_label(r->id, d, dn, n);
        return;
    }
    if (r->kind == ROW_RES || r->kind == ROW_RATE) {
        /* list drawn AUTO first; the candidate is ui->oe_* (applied only on OK) */
        int w[OUT_MAX_RES + 1] = { 0 }, h[OUT_MAX_RES + 1] = { 0 }, m[OUT_MAX_RATES + 1] = { 0 };
        int cnt, i = 0;
        if (r->kind == ROW_RES) {
            cnt = out_res_list(ui, w + 1, h + 1) + 1;
            for (int k = 1; k < cnt; k++)
                if (w[k] == ui->oe_w && h[k] == ui->oe_h) i = k;
            out_res_label(w[i], h[i], cur, n);
            if (i > 0) out_res_label(w[i - 1], h[i - 1], up, n);
            if (i + 1 < cnt) out_res_label(w[i + 1], h[i + 1], dn, n);
        } else {
            cnt = out_rate_list(ui, ui->oe_w, ui->oe_h, m + 1) + 1;
            for (int k = 1; k < cnt; k++)
                if (m[k] - ui->oe_mhz <= 20 && ui->oe_mhz - m[k] <= 20) i = k;
            out_rate_label(m[i], cur, n);
            if (i > 0) out_rate_label(m[i - 1], up, n);
            if (i + 1 < cnt) out_rate_label(m[i + 1], dn, n);
        }
        return;
    }
    int b, ch, khz = ui->val[UI_SET_FREQ_MHZ] * 1000;
    int on = ui_cur_channel(ui, khz, &b, &ch);
    if (r->kind == ROW_FREQ) {
        int m = ui->val[UI_SET_FREQ_MHZ];
        snprintf(cur, (size_t)n, "%d MHz", m);
        if (m < UI_FREQ_MAX_MHZ) snprintf(up, (size_t)n, "%d", m + 1);
        if (m > UI_FREQ_MIN_MHZ) snprintf(dn, (size_t)n, "%d", m - 1);
        return;
    }
    if (!on) {
        snprintf(cur, (size_t)n, "-");
        return;
    }
    if (r->kind == ROW_BAND) {
        int pb = (b + UI_BANDS - 1) % UI_BANDS, nb = (b + 1) % UI_BANDS;
        snprintf(cur, (size_t)n, "%c \xC2\xB7 %s", ui_band_letter(b), ui_band_name(b));
        snprintf(up, (size_t)n, "%c \xC2\xB7 %s", ui_band_letter(pb), ui_band_name(pb));
        snprintf(dn, (size_t)n, "%c \xC2\xB7 %s", ui_band_letter(nb), ui_band_name(nb));
    } else {
        snprintf(cur, (size_t)n, "%d", ch + 1);
        if (ch < 7) snprintf(up, (size_t)n, "%d", ch + 2);
        if (ch > 0) snprintf(dn, (size_t)n, "%d", ch);
    }
}

static int wrap_lines(dc_t *c, int f, float size, float maxw, const char *str, int *starts, int *lens, int maxl);

/* the help line for row r as the menu shows it now (row text, per-value text, messages) */
const char *ui_help_text(const ui_t *ui, const ui_row_t *r, char *buf, int n)
{
    const ui_view_t *v = &ui->v;
    const char *help = r->help;
    if (r->kind == ROW_SET && r->id == UI_SET_ASPECT) help = aspect_help(ui->val[UI_SET_ASPECT]);
    if (r->kind == ROW_INFO && r->id == INFO_SCREEN && v->screen_why[0]) help = v->screen_why;
    if (r->kind == ROW_ACTION && r->id == ACT_HDMI_TEST && v->ht_msg) {
        if (v->ht_msg == 1) {
            char a[24], b[24];
            out_res_label(ui->val[UI_SET_OUT_W], ui->val[UI_SET_OUT_H], a, sizeof a); out_rate_label(ui->val[UI_SET_OUT_MILLIHZ], b, sizeof b);
            snprintf(buf, (size_t)n, "Kept %s at %s. Resolution and Refresh rate AUTO give the automatic choice back.", a, b);
            help = buf;
        } else if (v->ht_msg == 2) help = "No mode kept: the one before is back.";
        else help = "This screen offers no modes to try.";
    }
    if (v->out_msg) help = "That display mode could not be set; the screen stays as it was.";
    else if (r->kind == ROW_ACTION && r->id == ACT_BACK_HD && v->hd_armed)
        help = "Press OK again within 5 seconds to switch to HD; ESC or an arrow cancels.";
    else if (r->kind == ROW_ACTION && r->id == ACT_DIAG && v->diag) {
        if (v->diag == 1) help = "Capturing the radio signal (1 s); the picture goes on as usual.";
        else if (v->diag == 2) help = "Writing the capture to the card; this takes a few seconds.";
        else if (v->diag == 3) { snprintf(buf, (size_t)n, "Saved %s in the DVR folder of the card: attach it to your bug report.", v->diag_msg[0] ? v->diag_msg : "the .zip"); help = buf; }
        else { snprintf(buf, (size_t)n, "Not saved: %s.", v->diag_msg[0] ? v->diag_msg : "the card could not be written"); help = buf; }
    }
    if (r->kind == ROW_INFO && r->id == INFO_ABOUT && help && !strncmp(help, DEF_PRODUCT, strlen(DEF_PRODUCT))) {
        snprintf(buf, (size_t)n, "%s%s", ui->th_product, help + strlen(DEF_PRODUCT));
        help = buf;
    }
    return help ? help : "";
}

/* lines the help text needs in the menu's help area when drawn for a surface of height screen_h
 * (the menu shows at most 2) */
int ui_help_lines(ui_t *ui, int screen_h, const char *help)
{
    dc_t c;
    memset(&c, 0, sizeof c);
    c.ui = ui;
    c.o = ui->osd;
    c.s = screen_h / 720.0f;
    int st[16], ln[16];
    return wrap_lines(&c, SB, 16, MENU_W - 44, help, st, ln, 16);
}

static int wrap_lines(dc_t *c, int f, float size, float maxw, const char *str, int *starts, int *lens, int maxl)
{
    int n = 0;
    const char *p = str;
    while (*p && n < maxl) {
        while (*p == ' ') p++;
        if (!*p) break;
        int best = -1, i = 0;
        for (;;) {
            while (p[i] && p[i] != ' ') i++;
            if (best >= 0 && osd_text_width_n(c->o, f, size * c->s, 0, p, i) / c->s > maxw) break;
            best = i;
            if (!p[i]) break;
            i++;
        }
        starts[n] = (int)(p - str);
        lens[n] = best;
        n++;
        p += best;
    }
    return n;
}

static float row_height(dc_t *c, int ri, const ui_row_t *r, int sel, float header_h)
{
    ui_t *ui = c->ui;
    (void)ri;
    if (!ui_row_visible(ui, r)) return 0;
    if (r->kind == ROW_HEADER) return header_h;
    if (sel && ui->editing) return 96;
    if (sel && r->kind == ROW_ACTION && r->id == ACT_DETAILS && ui->details)
        return 36 + (c->v->out_w > 0 ? 4 : 3) * 22 + 10;
    if (r->kind == ROW_SET && r->id == UI_SET_DISPLAY && c->v->display_hint[0]) return 36 + 20;   /* hint line */
    if (r->kind == ROW_SET && r->id == UI_SET_ANTENNA && c->v->antenna_hint[0]) return 36 + 20;
    return 36;
}

static void draw_details(dc_t *c, float x, float y)
{
    const ui_view_t *v = c->v;
    char buf[96], t[24];
    const char *lab[4] = { "SIGNAL", "ANTENNA", "DROPS", "OUTPUT" };
    for (int i = 0; i < (v->out_w > 0 ? 4 : 3); i++) {
        float bl = y + i * 22 + OSD_ASC * 15;
        text(c, SB, 15, 1, x, bl, C_QUIET, lab[i]);
        if (i == 0) {
            if (v->locked) {
                fmt_time(t, sizeof t, v->lock_secs);
                snprintf(buf, sizeof buf, "%d dB \xC2\xB7 LOCKED FOR %s", v->cn, t);
            } else {
                snprintf(buf, sizeof buf, "%d dB \xC2\xB7 NO LOCK", v->cn);
            }
        } else if (i == 1) {
            if (v->share_a >= 0) snprintf(buf, sizeof buf, "A %d%% \xC2\xB7 B %d%% \xC2\xB7 NOW %c", v->share_a, 100 - v->share_a, v->antenna ? 'B' : 'A');
            else snprintf(buf, sizeof buf, "NOW %c", v->antenna ? 'B' : 'A');
        } else if (i == 2) {
            snprintf(buf, sizeof buf, "%d SINCE START", v->drops);
        } else {
            char a[24], b[24];
            out_res_label(v->out_w, v->out_h, a, sizeof a);
            out_rate_label(v->out_mhz, b, sizeof b);
            snprintf(buf, sizeof buf, "%s \xC2\xB7 %s", a, v->out_mhz > 0 ? b : "-");
        }
        text(c, SB, 15, 0, x + 92, bl, C_DATA, buf);
    }
}

static void draw_menu(dc_t *c)
{
    ui_t *ui = c->ui;
    const ui_view_t *v = c->v;
    int right = ui->val[UI_SET_MENU_SIDE] == 1;
    float p0 = right ? c->W - MENU_W : 0;
    fill(c, p0, 0, MENU_W, 720, C_PANEL);
    fill(c, p0, 0, MENU_W, BAR, C_ACCENT);

    /* title row */
    float bl = 3 + 16 + OSD_ASC * 20;
    text(c, BD, 20, 3, p0 + 22, bl, C_TEXT, c->ui->th_product_uc);
    {
        char t[48], cid[16];
        ui_chan_id(ui, v->khz, cid, sizeof cid);
        int b, ch;
        if (ui_cur_channel(ui, v->khz, &b, &ch)) snprintf(t, sizeof t, "%s \xC2\xB7 %d", cid, mhz_of(v->khz));
        else snprintf(t, sizeof t, "%d MHz", mhz_of(v->khz));
        float l = text_r(c, SB, 16, 0, p0 + MENU_W - 22, bl, C_DATA, t);
        if (v->rec) {
            fmt_rec(t, sizeof t, v->rec_secs);
            float l2 = text_r(c, SB, 16, 0, l - 14, bl, C_RECTXT, t);
            fill(c, l2 - 6 - 10, bl - 11, 10, 10, C_RECDOT);
        }
    }

    /* tabs */
    float tx = p0 + 22, tb = 55 + 8 + OSD_ASC * 16;
    for (int i = 0; i < UI_NTABS; i++) {
        if (!ui_tab_visible(ui, i)) continue;              /* (basic menu: a tab with no row left) */
        int on = i == ui->tab;
        float e = text(c, on ? BD : SB, 16, 1, tx, tb, on ? C_TEXT : C_QUIET, ui_tabs[i].name);
        if (on) fill(c, tx, 55 + 8 + 20.8f + 6, e - tx, OUTLINE, C_ACCENT);
        tx = e + 1 + 18;     /* + the trailing letter spacing CSS adds */
    }
    fill(c, p0, 92.8f, MENU_W, 2, C_DIM);

    /* footer: help (up to 2 lines) and key hints */
    const ui_tab_t *tab = &ui_tabs[ui->tab];
    int si = ui->sel[ui->tab];
    const ui_row_t *sr = &tab->rows[si];
    char about[160];
    const char *help = ui_help_text(ui, sr, about, sizeof about);
    int st[3], ln[3];
    int nl = wrap_lines(c, SB, 16, MENU_W - 44, help, st, ln, 2);
    if (nl < 1) nl = 1;

    /* vertical budget: rows from ry0 down to the footer. When the rows do not fit, take the space
     * from the header rows (30 -> 24), the gap above the footer (4 -> 0), the footer's bottom
     * padding (16 -> 10), and only then scroll. */
    float ry0 = 94.8f + 10, hh = 30, gap = 4, pad = 16, total = 0;
    int nheaders = 0;
    for (int i = 0; i < tab->nrows; i++) {
        total += row_height(c, i, &tab->rows[i], i == si, 30);
        nheaders += tab->rows[i].kind == ROW_HEADER;
    }
    float foot_h0 = 2 + 12 + nl * 20.8f + 8 + 20.2f;
    float over = ry0 + total + gap + foot_h0 + pad - 720;
    if (over > 0 && nheaders) {
        float d = over / nheaders;
        if (d > 6) d = 6;
        hh -= d;
        total -= d * nheaders;
        over -= d * nheaders;
    }
    if (over > 0) { float d = over < gap ? over : gap; gap -= d; over -= d; }
    if (over > 0) { float d = over < 6 ? over : 6; pad -= d; over -= d; }
    float fy = 720 - pad - foot_h0, ry1 = fy - gap;

    fill(c, p0, fy, MENU_W, 2, C_DIM);
    for (int i = 0; i < nl && help[0]; i++) {
        char line[160];
        int L = ln[i] < (int)sizeof line - 1 ? ln[i] : (int)sizeof line - 1;
        memcpy(line, help + st[i], (size_t)L);
        line[L] = 0;
        text(c, SB, 16, 0, p0 + 22, fy + 2 + 12 + i * 20.8f + OSD_ASC * 16, C_TEXT, line);
    }
    float hm = 720 - pad - 20.2f / 2, hx = p0 + 22;
    if (ui->editing) {
        hx = hint(c, hx, hm, 14, 7, 1, 6, "UP / DOWN", sr->kind == ROW_FREQ ? "1 MHz" : "CHANGE", 0) + 16;
        if (sr->kind == ROW_FREQ) hx = hint(c, hx, hm, 14, 7, 1, 6, "LEFT / RIGHT", "10 MHz", 0) + 16;
        hx = hint(c, hx, hm, 14, 7, 1, 6, "OK", (sr->kind == ROW_RES || sr->kind == ROW_RATE) ? "SET" : "KEEP", 0) + 16;
        hint(c, hx, hm, 14, 7, 1, 6, "ESC", "UNDO", 0);
    } else {
        hx = hint(c, hx, hm, 14, 7, 1, 6, "LEFT / RIGHT", "TAB", 0) + 16;
        const char *okw = "EDIT";
        if (sr->kind == ROW_ACTION) okw = sr->id == ACT_RECORDINGS ? "OPEN" : "RUN";
        else if (sr->kind == ROW_INFO || (sr->kind == ROW_SET && ui_setdesc[sr->id].nchoices == 1)) okw = NULL;
        if (okw) hx = hint(c, hx, hm, 14, 7, 1, 6, "OK", okw, 0) + 16;
        hint(c, hx, hm, 14, 7, 1, 6, "ESC", "BACK", 0);
    }

    float scroll = 0;
    if (total > ry1 - ry0) {
        float y = 0, sy0 = 0, sy1 = 0;
        for (int i = 0; i < tab->nrows; i++) {
            float h = row_height(c, i, &tab->rows[i], i == si, hh);
            if (i == si) { sy0 = y; sy1 = y + h; }
            y += h;
        }
        float avail = ry1 - ry0;
        if (sy1 > avail) scroll = sy1 - avail;
        if (sy0 - scroll < 0) scroll = sy0;
        if (scroll > total - avail) scroll = total - avail;
        if (scroll < 0) scroll = 0;
    }
    osd_clip(c->o, px(c, p0), px(c, ry0), px(c, p0 + MENU_W), px(c, ry1));
    float y = ry0 - scroll;
    float lx = p0 + 22, vr = p0 + MENU_W - 22;
    for (int i = 0; i < tab->nrows; i++) {
        const ui_row_t *r = &tab->rows[i];
        int sel = i == si;
        float h = row_height(c, i, r, sel, hh);
        if (!ui_row_visible(ui, r)) continue;
        if (r->kind == ROW_HEADER) {
            text(c, SB, 14, 2, lx, y + h - 4 - 18.2f + OSD_ASC * 14, C_QUIET, r->label);
            y += h;
            continue;
        }
        if (sel) {
            fill(c, p0 + 12, y, MENU_W - 24, h, C_SEL);
            frame(c, p0 + 12, y, MENU_W - 24, h, OUTLINE, C_ACCENT);
        }
        if (sel && ui->editing) {
            char cur[64], up[64], dn[64];
            edit_neighbours(c, r, cur, up, dn, 64);
            const char *hl = r->kind == ROW_FREQ ? "UP / DOWN 1 MHz \xC2\xB7 OK KEEP" :
                             (r->kind == ROW_RES || r->kind == ROW_RATE) ? "UP / DOWN CHOOSE \xC2\xB7 OK SET" :
                             "UP / DOWN CHANGE \xC2\xB7 OK KEEP";
            float le = text(c, BD, 18, 0, lx, y + 43.06f, C_TEXT, r->label);
            float he = text(c, SB, 14, 0, lx, y + 66.5f, C_QUIET, hl);
            float room = vr - (le > he ? le : he) - 16;
            if (up[0]) text_fit(c, SB, 15, 0, vr, y + 27.0f, room, 2, C_QUIET, up);
            text_fit(c, SB, 28, 0, vr, y + 57.58f, room, 2, C_ACCENT, cur);
            if (dn[0]) text_fit(c, SB, 15, 0, vr, y + 79.28f, room, 2, C_QUIET, dn);
        } else {
            char val[64];
            uint32_t col;
            int qs;
            row_value(c, r, val, sizeof val, &col, &qs);
            float lw = tw(c, SB, 18, 0, r->label);
            text(c, SB, 18, 0, lx, base_mid(y + 18, 18), C_TEXT, r->label);
            if (qs) text_fit(c, SB, 15, 1, vr, base_mid(y + 18, 15), vr - lx - lw - 16, 2, col, val);
            else text_fit(c, SB, 17, 0, vr, base_mid(y + 18, 17), vr - lx - lw - 16, 2, col, val);
            if (sel && r->kind == ROW_ACTION && r->id == ACT_DETAILS && ui->details) draw_details(c, lx, y + 36);
            if (r->kind == ROW_SET && r->id == UI_SET_DISPLAY && v->display_hint[0])
                text_fit(c, SB, 14, 0, lx, y + 36 + 8, vr - lx, 0, C_QUIET, v->display_hint);
            if (r->kind == ROW_SET && r->id == UI_SET_ANTENNA && v->antenna_hint[0])
                text_fit(c, SB, 14, 0, lx, y + 36 + 8, vr - lx, 0, C_QUIET, v->antenna_hint);
        }
        y += h;
    }
    osd_noclip(c->o);
}

/* "Keep this display mode?" in the middle of the screen; OK keeps, ESC or 10 s undo */
static void draw_out_confirm(dc_t *c)
{
    ui_t *ui = c->ui;
    const ui_view_t *v = c->v;
    char buf[96], a[24], b[24];
    float w = 600, h = 196, x0 = c->W / 2 - w / 2, y0 = 360 - h / 2;
    fill(c, x0, y0, w, h, C_GROUND);
    fill(c, x0, y0, w, BAR, C_ACCENT);
    frame(c, x0, y0, w, h, BORDER, C_QUIET);
    float x = x0 + 28, y = y0 + 3 + 22;
    text(c, BD, 26, 1, x, y + OSD_ASC * 26, C_TEXT, "Keep this display mode?");
    y += 34 + 10;
    out_res_label(ui->oc_new[0], ui->oc_new[1], a, sizeof a);
    out_rate_label(ui->oc_new[2], b, sizeof b);
    snprintf(buf, sizeof buf, "%s \xC2\xB7 %s", a, b);
    text_fit(c, SB, 22, 0, x, y + OSD_ASC * 22, w - 56, 0, C_DATA, buf);
    y += 29 + 8;
    snprintf(buf, sizeof buf, "Reverting in %d s", v->oc_secs);
    text(c, SB, 17, 0, x, y + OSD_ASC * 17, C_WARN, buf);
    float hm = y0 + h - 18 - 10;
    float hx = hint(c, x, hm, 15, 7, 1, 7, "OK", "KEEP", 0) + 18;
    hint(c, hx, hm, 15, 7, 1, 7, "ESC", "GO BACK", 0);
}

/* SIGNAL > HDMI test: the mode on trial, "Keep this one?", the next in N s */
static void draw_hdmi_test(dc_t *c)
{
    const ui_view_t *v = c->v;
    char buf[96], a[24], b[24];
    float w = 600, h = 196, x0 = c->W / 2 - w / 2, y0 = 360 - h / 2;
    fill(c, x0, y0, w, h, C_GROUND);
    fill(c, x0, y0, w, BAR, C_ACCENT);
    frame(c, x0, y0, w, h, BORDER, C_QUIET);
    float x = x0 + 28, y = y0 + 3 + 22;
    snprintf(buf, sizeof buf, "HDMI test %d of %d: keep this one?", v->ht_i + 1, v->ht_n);
    text_fit(c, BD, 26, 1, x, y + OSD_ASC * 26, w - 56, 0, C_TEXT, buf);
    y += 34 + 10;
    out_res_label(v->ht_w, v->ht_h, a, sizeof a);
    out_rate_label(v->ht_mhz, b, sizeof b);
    snprintf(buf, sizeof buf, "%s \xC2\xB7 %s", a, b);
    text_fit(c, SB, 22, 0, x, y + OSD_ASC * 22, w - 56, 0, C_DATA, buf);
    y += 29 + 8;
    if (v->ht_i + 1 < v->ht_n) snprintf(buf, sizeof buf, "The next mode in %d s", v->ht_secs);
    else snprintf(buf, sizeof buf, "Back to the mode before in %d s", v->ht_secs);
    text(c, SB, 17, 0, x, y + OSD_ASC * 17, C_WARN, buf);
    float hm = y0 + h - 18 - 10;
    float hx = hint(c, x, hm, 15, 7, 1, 7, "OK", "KEEP", 0) + 18;
    hx = hint(c, hx, hm, 15, 7, 1, 7, "RIGHT", "NEXT", 0) + 18;
    hint(c, hx, hm, 15, 7, 1, 7, "ESC", "STOP", 0);
}

/* ------------------------------------------------------------------ auto search */

static void also_heard(dc_t *c, int khz, char *buf, int n)
{
    const ui_view_t *v = c->v;
    int idx[3], lv[3], k = 0;
    int fb = -1, fch = -1;
    ui_channel_find(khz, &fb, &fch);
    for (int i = 0; i < 88; i++) {
        int f = ui_channel_khz(i / 8, i % 8);
        if (i == fb * 8 + fch || abs(f - khz) > 10000 || v->level[i] < 20) continue;
        /* insert by level, highest first */
        int l = v->level[i], j = k < 3 ? k++ : 3;
        while (j > 0 && lv[j - 1] < l) {
            if (j < 3) { idx[j] = idx[j - 1]; lv[j] = lv[j - 1]; }
            j--;
        }
        if (j < 3) { idx[j] = i; lv[j] = l; }
    }
    buf[0] = 0;
    if (!k) return;
    int o = snprintf(buf, (size_t)n, " \xC2\xB7 ALSO HEARD ON ");
    for (int i = 0; i < k && o < n; i++)
        o += snprintf(buf + o, (size_t)(n - o), "%s%c%d", i ? ", " : "", ui_band_letter(idx[i] / 8), idx[i] % 8 + 1);
}

static void draw_search(dc_t *c)
{
    ui_t *ui = c->ui;
    const ui_view_t *v = c->v;
    char buf[96], id[16];
    float X = (c->W - 1280) / 2;
    fill(c, 0, 0, c->W, 720, C_GROUND);
    fill(c, 0, 0, c->W, BAR, C_ACCENT);

    /* header */
    float bl = 3 + 30 + OSD_ASC * 34;
    float x = text(c, BD, 34, 3, X + 48, bl, C_TEXT, "AUTO SEARCH") + 18;
    int total = v->total > 0 ? v->total : 88;
    int done = v->phase == SP_RUNNING ? v->done : total;
    if (v->phase == SP_RUNNING) {
        if (v->search_khz > 0) {
            int b, ch;
            if (ui_channel_find(v->search_khz, &b, &ch))
                snprintf(buf, sizeof buf, "CHECKING %c%d \xC2\xB7 %d MHz", ui_band_letter(b), ch + 1, mhz_of(v->search_khz));
            else snprintf(buf, sizeof buf, "CHECKING %d MHz", mhz_of(v->search_khz));
        } else snprintf(buf, sizeof buf, "STARTING");
    } else if (v->phase == SP_LIST) {
        int np = 0;
        for (int i = 0; i < v->n_found; i++) np += v->found[i].has_picture;
        snprintf(buf, sizeof buf, "DONE \xC2\xB7 %d WITH A PICTURE", np);
    } else {
        ui_chan_id(ui, v->khz, id, sizeof id);
        snprintf(buf, sizeof buf, "NO PICTURE FOUND \xC2\xB7 BACK TO %s", id);
    }
    text(c, SB, 18, 0, x, bl, v->phase == SP_NOTHING ? C_WARN : C_QUIET, buf);
    snprintf(buf, sizeof buf, "%d / %d", done, total);
    text_r(c, SB, 26, 0, X + 1232, bl, C_DATA, buf);
    float py = 3 + 30 + 44.2f + 14;
    fill(c, X + 48, py, 1184, 6, C_DIM);
    fill(c, X + 48, py, 1184.0f * (done > total ? total : done) / total, 6, C_ACCENT);

    /* left: bar graph */
    float top = py + 6 + 26;
    text(c, SB, 15, 2, X + 48, top + OSD_ASC * 15, C_QUIET, "SIGNAL ON EVERY CHANNEL");
    float gy = top + 19.5f + 8, gh = 330;
    for (int g = 0; g < UI_BANDS; g++) {
        float gx = X + 48 + g * 68;
        for (int k = 0; k < 8; k++) {
            int i = g * 8 + k;
            float h;
            uint32_t col;
            int scanned = v->phase != SP_RUNNING ? i < total : i < v->done;
            if (!scanned) {
                h = gh * 0.03f;
                col = C_DIM;
            } else {
                int l = v->level[i];
                h = gh * (l < 2 ? 2 : (l > 100 ? 100 : l)) / 100.0f;
                col = l >= 20 ? C_TEXT : C_QUIET;
                int f = ui_channel_khz(g, k);
                for (int j = 0; j < v->n_found; j++)
                    if (v->found[j].has_picture && mhz_of(v->found[j].khz) == f / 1000) col = C_ACCENT;
            }
            fill(c, gx + k * 8, gy + gh - h, 6, h, col);
        }
        snprintf(buf, sizeof buf, "%c", ui_band_letter(g));
        int started = v->phase != SP_RUNNING || g * 8 < v->done;
        text_c(c, SB, 17, 0, gx + 31, gy + gh + 2 + 8 + OSD_ASC * 17, started ? C_TEXT : C_QUIET, buf);
    }
    fill(c, X + 48, gy + gh, 772, BORDER, C_QUIET);
    {
        const char *note = "The picture is off while searching. A channel counts only if a video picture locks on it, so WiFi and digital links are left out.";
        int st[3], ln[3];
        int nl = wrap_lines(c, SB, 16, 772, note, st, ln, 3);
        float ny = gy + gh + 2 + 8 + 22.1f + 8 + 10;
        for (int i = 0; i < nl; i++) {
            char line[160];
            memcpy(line, note + st[i], (size_t)ln[i]);
            line[ln[i]] = 0;
            text(c, SB, 16, 0, X + 48, ny + i * 20.8f + OSD_ASC * 16, C_QUIET, line);
        }
    }

    /* right: results */
    float rx = X + 860, rw = 372;
    text(c, SB, 15, 2, rx, top + OSD_ASC * 15, C_QUIET, v->phase == SP_RUNNING ? "FOUND SO FAR" : "FOUND");
    float cy = gy, ch_ = 84.9f, foot_top = 720 - 26 - 23.4f;
    int fit = (int)((foot_top - 8 - cy + 8) / (ch_ + 8));
    if (fit < 1) fit = 1;
    int first = 0;
    if (ui->s_sel >= fit) first = ui->s_sel - fit + 1;
    if (v->n_found == 0) {
        text(c, SB, 16, 0, rx, cy + 12 + OSD_ASC * 16, C_QUIET, v->phase == SP_RUNNING ? "NOTHING YET" : "NOTHING");
    }
    for (int i = first; i < v->n_found && i < first + fit; i++) {
        float y = cy + (i - first) * (ch_ + 8);
        int sel = i == ui->s_sel;
        int pic = v->found[i].has_picture;
        fill(c, rx, y, rw, ch_, sel ? C_SEL : C_CELL);
        if (sel) frame(c, rx, y, rw, ch_, OUTLINE, C_ACCENT);
        float b1 = y + 12 + 28.63f;
        int b, chn;
        float xx = rx + 14;
        if (ui_channel_find(v->found[i].khz, &b, &chn)) {
            snprintf(id, sizeof id, "%c%d", ui_band_letter(b), chn + 1);
            xx = text(c, SB, 34, 0, xx, b1, pic ? C_TEXT : C_QUIET, id) + 12;
        }
        snprintf(buf, sizeof buf, "%d", mhz_of(v->found[i].khz));
        text(c, SB, 22, 0, xx, b1, pic ? C_DATA : C_QUIET, buf);
        snprintf(buf, sizeof buf, "%d dB", v->found[i].cn_db);
        text_r(c, SB, 22, 0, rx + rw - 14, b1, pic ? C_TEXT : C_QUIET, buf);
        char ah[64];
        if (pic) {
            also_heard(c, v->found[i].khz, ah, sizeof ah);
            snprintf(buf, sizeof buf, "%s%s", v->found[i].pal ? "PAL" : "NTSC", ah);
        } else {
            snprintf(buf, sizeof buf, "NO PICTURE \xC2\xB7 NOT AN ANALOG SIGNAL");
        }
        text_fit(c, SB, 15, 0, rx + 14, y + 12 + 35.41f + 6 + OSD_ASC * 15, rw - 28, 0, C_QUIET, buf);
    }

    /* footer */
    float fm = 720 - 26 - 23.4f / 2, fx = X + 48;
    char old[16];
    ui_chan_id(ui, v->khz, old, sizeof old);
    if (v->n_found > 0) {
        fx = hint(c, fx, fm, 16, 8, 1, 7, "UP / DOWN", "PICK", 0) + 20;
        int b, chn;
        if (ui->s_sel < v->n_found && ui_channel_find(v->found[ui->s_sel].khz, &b, &chn))
            snprintf(buf, sizeof buf, "WATCH %c%d", ui_band_letter(b), chn + 1);
        else if (ui->s_sel < v->n_found)
            snprintf(buf, sizeof buf, "WATCH %d", mhz_of(v->found[ui->s_sel].khz));
        else snprintf(buf, sizeof buf, "WATCH");
        fx = hint(c, fx, fm, 16, 8, 1, 7, "OK", buf, 0) + 20;
    }
    snprintf(buf, sizeof buf, v->phase == SP_RUNNING ? "CANCEL, STAY ON %s" : "BACK TO %s", old);
    hint(c, fx, fm, 16, 8, 1, 7, "ESC", buf, 0);
    text_r(c, BD, 18, 3, X + 1232, base_mid(fm, 18), C_TEXT, c->ui->th_product_uc);
}

/* ------------------------------------------------------------------ start screen */

/* ------------------------------------------------------------------ recordings and player */

/* "26 NOV 14:03" from seconds since 1970, taken as is (no time zone) */
static void fmt_date(char *buf, int n, long long t)
{
    static const char *mon[12] = { "JAN", "FEB", "MAR", "APR", "MAY", "JUN", "JUL", "AUG", "SEP", "OCT", "NOV", "DEC" };
    long long days = t / 86400, rem = t % 86400;
    if (rem < 0) { rem += 86400; days--; }
    days += 719468;                                  /* civil_from_days (H. Hinnant) */
    long long era = (days >= 0 ? days : days - 146096) / 146097;
    unsigned doe = (unsigned)(days - era * 146097);
    unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    unsigned mp = (5 * doy + 2) / 153;
    unsigned d = doy - (153 * mp + 2) / 5 + 1;
    unsigned m = mp < 10 ? mp + 3 : mp - 9;
    snprintf(buf, (size_t)n, "%u %s %02d:%02d", d, mon[m - 1], (int)(rem / 3600), (int)(rem / 60 % 60));
}

static void fmt_size(char *buf, int n, int mb)
{
    if (mb < 0) snprintf(buf, (size_t)n, "-");
    else if (mb >= 1024) snprintf(buf, (size_t)n, "%.1f GB", mb / 1024.0);
    else snprintf(buf, (size_t)n, "%d MB", mb);
}

static void draw_recordings(dc_t *c)
{
    ui_t *ui = c->ui;
    const ui_view_t *v = c->v;
    int right = ui->val[UI_SET_MENU_SIDE] == 1;
    float p0 = right ? c->W - PANEL_W : 0;
    char buf[96];
    int n = ui->nrecs;
    fill(c, p0, 0, PANEL_W, 720, C_PANEL);
    fill(c, p0, 0, PANEL_W, BAR, C_ACCENT);

    /* header */
    float bl = 3 + 18 + OSD_ASC * 26;
    text(c, BD, 26, 2, p0 + 24, bl, C_TEXT, "RECORDINGS");
    float xr = p0 + PANEL_W - 24;
    if (v->rec) {
        fmt_rec(buf, sizeof buf, v->rec_secs);
        float l = text_r(c, SB, 17, 0, xr, bl, C_RECTXT, buf);
        fill(c, l - 8 - 12, bl - 12, 12, 12, C_RECDOT);
    } else {
        snprintf(buf, sizeof buf, "%d FILE%s", n, n == 1 ? "" : "S");
        text_r(c, SB, 17, 0, xr, bl, C_QUIET, buf);
    }

    /* list: REC_VISIBLE rows of 50, gap 4 */
    float lx = p0 + 24, lw = 604, ly = 88, rh = 50, pitch = 54;
    float c_len = lx + 380, c_size = lx + lw - 16;
    if (n == 0) {
        text(c, SB, 20, 0, lx, base_mid(ly + rh / 2, 20), C_QUIET, "NO RECORDINGS YET");
    } else {
        float hb = base_top(66.8f, 14, 1.3f);
        text(c, SB, 14, 1, lx + 16, hb, C_QUIET, "DATE");
        text_r(c, SB, 14, 1, c_len, hb, C_QUIET, "LENGTH");
        text_r(c, SB, 14, 1, c_size, hb, C_QUIET, "SIZE");
    }
    for (int k = 0; k < REC_VISIBLE && ui->rl_first + k < n; k++) {
        int i = ui->rl_first + k;
        const ui_rec_info_t *r = &ui->recs[i];
        float y = ly + k * pitch, mid = y + rh / 2;
        int sel = i == ui->rl_sel;
        fill(c, lx, y, lw, rh, sel ? C_SEL : C_CELL);
        if (sel) frame(c, lx, y, lw, rh, OUTLINE, C_ACCENT);
        fmt_date(buf, sizeof buf, r->mtime);
        float e = text(c, SB, 20, 0, lx + 16, base_mid(mid, 20), C_TEXT, buf);
        if (sel && v->del_armed) {
            text_fit(c, SB, 15, 1, c_size, base_mid(mid, 15), c_size - e - 16, 2, C_WARN, "PRESS REC AGAIN TO DELETE");
            continue;
        }
        if (r->seconds >= 0) fmt_time(buf, sizeof buf, r->seconds);
        else snprintf(buf, sizeof buf, "-");
        text_r(c, SB, 20, 0, c_len, base_mid(mid, 20), C_DATA, buf);
        fmt_size(buf, sizeof buf, r->size_mb);
        text_r(c, SB, 17, 0, c_size, base_mid(mid, 17), C_QUIET, buf);
    }
    if (v->rl_msg) text(c, SB, 17, 1, lx, base_mid(655, 17), C_WARN, "CANNOT PLAY THIS FILE");
    /* thin scroll indicator */
    if (n > REC_VISIBLE) {
        float tx = lx + lw + 6, ty = ly, th = REC_VISIBLE * pitch - 4;
        fill(c, tx, ty, 4, th, C_DIM);
        float kh = th * REC_VISIBLE / n;
        if (kh < 12) kh = 12;
        float ky = ty + (th - kh) * ui->rl_first / (n - REC_VISIBLE);
        fill(c, tx, ky, 4, kh, C_ACCENT);
    }

    /* footer hints; REC means DELETE on this screen, and the footer says so */
    float fm = 720 - 16 - 21.5f / 2, x = p0 + 24;
    if (v->del_armed) {
        x = chip(c, x, fm, 15, 7, 1, "REC", C_NOSIG, C_TEXT);
        x = text(c, SB, 15, 0, x + 7, base_mid(fm, 15), C_QUIET, "AGAIN: DELETE FOR GOOD") + 18;
        hint(c, x, fm, 15, 7, 1, 7, "ESC", "KEEP IT", 0);
    } else {
        if (n > 1) x = hint(c, x, fm, 15, 7, 1, 7, "UP / DOWN", "MOVE", 0) + 18;
        if (n > 0 && ui->ops.rec_play) x = hint(c, x, fm, 15, 7, 1, 7, "OK", "PLAY", 0) + 18;
        if (n > 0 && ui->ops.rec_delete) {
            x = chip(c, x, fm, 15, 7, 1, "REC", C_NOSIG, C_TEXT);
            x = text(c, SB, 15, 0, x + 7, base_mid(fm, 15), C_QUIET, "DELETE, NOT RECORD") + 18;
        }
        hint(c, x, fm, 15, 7, 1, 7, "ESC", "BACK", 0);
    }

    /* the selected file's name, in the free part of the picture (like the channel panel's cursor box) */
    float bx0 = right ? c->PL + 24 : p0 + PANEL_W + 24;
    float bx1 = right ? p0 - 24 : c->PR - 24;
    float bh = 12 + 39 + 12, byy = 720 - 28 - bh;
    if (n > 0 && bx1 - bx0 > 200) {
        fill(c, bx0, byy, bx1 - bx0, bh, C_PANEL);
        float cbl = byy + 12 + OSD_ASC * 30;
        float cx = text(c, SB, 15, 2, bx0 + 18, cbl, C_QUIET, "FILE") + 12;
        text_fit(c, SB, 22, 0, cx, cbl, bx1 - 18 - cx, 0, C_DATA, ui->recs[ui->rl_sel].name);
    }
}

/* live view while recording and the banner is hidden: REC and the time in the top right corner of
 * the picture, on a small panel so that it reads over any picture */
static void draw_rec_mark(dc_t *c)
{
    const ui_view_t *v = c->v;
    char buf[32];
    fmt_rec(buf, sizeof buf, v->rec_secs);
    float w = 10 + 14 + 8 + tw(c, SB, 20, 0, buf) + 10, h = 6 + 26 + 6;
    float x = c->PR - 24 - w, y = 24, mid = y + h / 2;
    fill(c, x, y, w, h, C_PANEL);
    fill(c, x + 10, mid - 7, 14, 14, C_RECDOT);
    text(c, SB, 20, 0, x + 10 + 14 + 8, base_mid(mid, 20), C_RECTXT, buf);
}

/* live view, the SoC hot (from 70 C; its trip is 75 C) or the CPU clock capped by the thermal limit: a warning in the
 * top left corner of the picture, over the banner too: "HOT 72 C", "HOT 76 C  CPU 1416 MHz" */
static void draw_heat_mark(dc_t *c)
{
    const ui_view_t *v = c->v;
    char buf[48];
    if (v->heat_mhz > 0 && v->heat_c < 70) snprintf(buf, sizeof buf, "CPU %d MHz", v->heat_mhz);   /* (capped, not hot: another limit) */
    else if (v->heat_mhz > 0) snprintf(buf, sizeof buf, "HOT %d \xC2\xB0" "C  CPU %d MHz", v->heat_c, v->heat_mhz);
    else snprintf(buf, sizeof buf, "HOT %d \xC2\xB0" "C", v->heat_c);
    float w = 12 + tw(c, SB, 20, 0, buf) + 12, h = 6 + 26 + 6;
    float x = c->PL + 24, y = 24, mid = y + h / 2;
    fill(c, x, y, w, h, C_PANEL);
    fill(c, x, y, 4, h, C_WARN);
    text(c, SB, 20, 0, x + 12, base_mid(mid, 20), C_WARN, buf);
}

/* the player's bar: in the banner's place and style */
static void draw_player(dc_t *c)
{
    ui_t *ui = c->ui;
    const ui_view_t *v = c->v;
    char buf[64];
    float x0 = c->PL + 24, w = 912, h = 3 + 14 + 26 + 12 + 6 + 16, y0 = 720 - 28 - h;
    fill(c, x0, y0, w, h, C_PANEL);
    fill(c, x0, y0, w, BAR, C_ACCENT);
    float mid = y0 + 3 + 14 + 13, x = x0 + 24;
    /* state symbol: a triangle while playing, two bars while paused */
    if (v->pl_paused) {
        fill(c, x, mid - 11, 7, 22, C_TEXT);
        fill(c, x + 13, mid - 11, 7, 22, C_TEXT);
    } else {
        osd_triangle_right(c->o, c->d, x * c->s, (mid - 11) * c->s, 20 * c->s, 22 * c->s, C_TEXT);
    }
    x += 20 + 16;
    fmt_date(buf, sizeof buf, ui->pl_info.mtime);
    x = text(c, SB, 20, 0, x, base_mid(mid, 20), C_TEXT, buf) + 24;
    char a[16], b[16];
    fmt_time(a, sizeof a, v->pl_secs);
    fmt_time(b, sizeof b, v->pl_total);
    snprintf(buf, sizeof buf, "%s / %s", a, b);
    text(c, SB, 20, 0, x, base_mid(mid, 20), C_DATA, buf);
    /* key hints, right aligned */
    const char *ok = v->pl_paused ? "PLAY" : "PAUSE";
    float hw = hint_w(c, 15, 7, 7, "OK", ok, 0) + 18 + hint_w(c, 15, 7, 7, "LEFT / RIGHT", "10 s", 0) + 18 +
               hint_w(c, 15, 7, 7, "ESC", "BACK", 0);
    float hx = x0 + w - 24 - hw;
    hx = hint(c, hx, mid, 15, 7, 1, 7, "OK", ok, 0) + 18;
    hx = hint(c, hx, mid, 15, 7, 1, 7, "LEFT / RIGHT", "10 s", 0) + 18;
    hint(c, hx, mid, 15, 7, 1, 7, "ESC", "BACK", 0);
    /* progress */
    float ty = mid + 13 + 12, tw_ = w - 48;
    fill(c, x0 + 24, ty, tw_, 6, C_DIM);
    if (v->pl_total > 0) {
        int sec = v->pl_secs < 0 ? 0 : (v->pl_secs > v->pl_total ? v->pl_total : v->pl_secs);
        fill(c, x0 + 24, ty, tw_ * sec / v->pl_total, 6, C_ACCENT);
    }
}

static void draw_start(dc_t *c)
{
    const ui_view_t *v = c->v;
    char buf[96];
    fill(c, 0, 0, c->W, 720, C_GROUND);
    fill(c, 0, 0, c->W, BAR, C_ACCENT);
    float x = c->PL + 64;
    char l1[64], l2[64];
    const char *t = c->ui->th_title, *nl = strchr(t, '\n');
    int nlines = nl ? 2 : 1;
    snprintf(l1, sizeof l1, "%.*s", nl ? (int)(nl - t) : (int)strlen(t), t);
    snprintf(l2, sizeof l2, "%s", nl ? nl + 1 : "");
    float th = nlines * 79.8f;
    float h = th + 22 + 31.2f + 22 + 50.2f + 22 + 26.8f;
    float y = (720 - h) / 2;
    float tmax = c->W - x - 32;
    text_fit(c, BD, 84, 1, x, base_top(y, 84, 0.95f), tmax, 0, C_TEXT, l1);
    if (nlines == 2) text_fit(c, BD, 84, 1, x, base_top(y + 79.8f, 84, 0.95f), tmax, 0, C_TEXT, l2);
    y += th + 22;
    text_fit(c, SB, 24, 0, x, base_top(y, 24, 1.3f), tmax, 0, C_DATA, c->ui->th_tagline);
    y += 31.2f + 22;
    snprintf(buf, sizeof buf, "version %s", c->ui->version[0] ? c->ui->version : "-");
    text(c, SB, 17, 0, x, base_top(y, 17, 1.3f), C_QUIET, buf);
    text(c, SB, 17, 0, x, base_top(y + 22.1f + 6, 17, 1.3f), C_QUIET, "radio firmware is loaded into memory only, nothing is flashed");
    y += 50.2f + 22 + 6;
    float mid = y + 10.4f;
    fill(c, x, mid - 3, 220, 6, C_DIM);
    fill(c, x, mid - 3, 220.0f * v->start_step / 10, 6, C_ACCENT);
    text(c, SB, 16, 1, x + 232, base_mid(mid, 16), C_QUIET, "STARTING RADIO");
}

/* ------------------------------------------------------------------ entry */

void ui_render(ui_t *ui, ui_surface_t *dst)
{
    dc_t c;
    memset(&c, 0, sizeof c);
    c.ui = ui;
    c.o = ui->osd;
    c.d = dst;
    c.s = dst->h / 720.0f;
    c.W = dst->w / c.s;
    c.PL = (c.W - 960) / 2;
    c.PR = c.PL + 960;
    c.v = &ui->v;
    c.th = &ui->theme;
    osd_noclip(c.o);
    osd_clear(dst, 0);

    switch (ui->v.state) {
    case ST_START:  draw_start(&c); break;
    case ST_SEARCH: draw_search(&c); break;
    case ST_LIVE:
        if (ui->v.nosig) draw_nosig(&c, c.PL, c.PR);
        if (ui->v.banner) draw_banner(&c);
        if (ui->v.rec_mark) draw_rec_mark(&c);
        if (ui->v.heat) draw_heat_mark(&c);
        break;
    case ST_CHANNELS:
    case ST_MENU: {
        int right = ui->val[UI_SET_MENU_SIDE] == 1;
        float pw = ui->v.state == ST_MENU ? MENU_W : PANEL_W;
        if (ui->v.state == ST_MENU) draw_menu(&c);
        else draw_channels(&c);
        if (ui->v.nosig) {
            float f0 = right ? c.PL : (pw > c.PL ? pw : c.PL);
            float f1 = right ? (c.W - pw < c.PR ? c.W - pw : c.PR) : c.PR;
            draw_nosig(&c, f0, f1);
        }
        if (ui->v.state == ST_MENU && ui->v.oc_active) draw_out_confirm(&c);
        if (ui->v.state == ST_MENU && ui->v.ht_active) draw_hdmi_test(&c);
        break;
    }
    case ST_RECORDINGS: {
        int right = ui->val[UI_SET_MENU_SIDE] == 1;
        draw_recordings(&c);
        if (ui->v.nosig) {
            float f0 = right ? c.PL : (PANEL_W > c.PL ? PANEL_W : c.PL);
            float f1 = right ? (c.W - PANEL_W < c.PR ? c.W - PANEL_W : c.PR) : c.PR;
            draw_nosig(&c, f0, f1);
        }
        break;
    }
    case ST_PLAYER:
        if (ui->v.pl_bar) draw_player(&c);
        break;
    }
}
