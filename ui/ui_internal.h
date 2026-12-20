// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
/* Internal state of the AnalogAscention UI, shared by ui.c, ui_draw.c and settings.c. */
#ifndef ANALOGASCENTION_UI_INTERNAL_H
#define ANALOGASCENTION_UI_INTERNAL_H

#include "ui.h"
#include "osd.h"

/* ------------------------------------------------------------------ settings (settings.c) */

typedef struct { int value; const char *label; } ui_choice_t;

typedef struct {
    const char *key;            /* settings file key; NULL = not saved */
    const char *name;           /* row label */
    int def, min, max;          /* numeric range when choices == NULL */
    const ui_choice_t *choices;
    int nchoices;
    int wrap;                   /* stepping wraps around (choice lists) */
    int has_auto;               /* numeric with an AUTO value (UI_AUTO) below min */
    const char *unit;           /* appended to numeric labels */
    int sign;                   /* show '+' on positive numbers */
    int picture;                /* reset by "Reset picture" */
    int step;                   /* numbers: the step of one key press (0 = 1) */
    int big;                    /* numbers: the step of LEFT / RIGHT and of a held key (0 = step) */
    int dec;                    /* numbers: shown with this many decimals (the value in 1/10^dec) */
} ui_setdesc_t;

extern const ui_setdesc_t ui_setdesc[UI_SET_COUNT];

int  set_valid(int id, int v);
int  set_step(int id, int v, int up);          /* UP moves to the value drawn above the current one */
int  set_step_n(int id, int v, int up, int big);   /* the same; big: the row's big step */
void set_label(int id, int v, char *buf, int n);
void set_defaults(int *val);
/* picture presets: UI_SLOTS slots of the UI_SLOT_N picture settings listed in ui_slot_ids */
#define UI_SLOTS 3
#define UI_SLOT_N 14
extern const int ui_slot_ids[UI_SLOT_N];
typedef struct { int val[UI_SLOTS][UI_SET_COUNT]; unsigned char used[UI_SLOTS]; } ui_slots_t;
int  set_load(const char *path, int *val, ui_slots_t *sl);        /* 0 = loaded; sl may be NULL */
int  set_save(const char *path, const int *val, const ui_slots_t *sl);   /* 0 = written */

/* ------------------------------------------------------------------ menu rows (ui.c) */

enum { ROW_HEADER, ROW_SET, ROW_BAND, ROW_CHAN, ROW_FREQ, ROW_ACTION, ROW_INFO, ROW_RES, ROW_RATE };
enum { HDR_PLAIN, HDR_OUTPUT };      /* id of a ROW_HEADER: HDR_OUTPUT is shown only with the display-mode ops */
enum { ACT_SEARCH, ACT_RESET, ACT_RECORD, ACT_BACK_HD, ACT_DETAILS, ACT_RECORDINGS, ACT_DIAG, ACT_SLOT_SAVE, ACT_SLOT_LOAD, ACT_GOGGLE, ACT_HDMI_TEST };
enum { INFO_FORMAT, INFO_SPACE, INFO_ABOUT, INFO_IMAGE, INFO_TEMP, INFO_SCREEN };

/* level: LV_BASIC rows show always (an everyday pilot's rows); LV_ADV rows only with SYSTEM > Advanced settings ON
 * (ui_set_advanced_toggle). A new row names its level as the last field; headers are LV_BASIC and hide by themselves
 * when nothing under them shows. */
enum { LV_BASIC, LV_ADV };
typedef struct { int kind, id; const char *label; const char *help; int level; } ui_row_t;
typedef struct { const char *name; const ui_row_t *rows; int nrows; } ui_tab_t;

#define UI_NTABS 5
extern const ui_tab_t ui_tabs[UI_NTABS];

/* ------------------------------------------------------------------ state */

/* same values as enum ui_screen */
enum { ST_START, ST_LIVE, ST_CHANNELS, ST_MENU, ST_SEARCH, ST_RECORDINGS, ST_PLAYER };
enum { SP_RUNNING, SP_LIST, SP_NOTHING };

#define START_MS        2000
#define BANNER_MS       4000
#define NOSIG_DELAY_MS  500
#define HD_ARM_MS       5000
#define SAVE_DELAY_MS   2000
#define NOTHING_MS      3000
#define CN_UPDATE_MS    250
#define DEL_ARM_MS      5000
#define PLAYER_BAR_MS   4000
#define REC_MAX         2000    /* recordings listed at most */
#define REC_VISIBLE     10      /* rows on the RECORDINGS screen */
#define PLAY_START_MS   3000    /* rec_play said ok but st.playing never came: give up */
#define MSG_MS          3000    /* "CANNOT PLAY THIS FILE" */
#define OUT_MAX_RES     8       /* resolutions listed */
#define OUT_MAX_RATES   16      /* rates listed for one resolution */
#define OUT_CONFIRM_MS  10000   /* a new display mode is undone unless OK comes within this */
#define HT_MAX          8       /* SIGNAL > HDMI test: at most this many modes, each shown OUT_CONFIRM_MS */
#define KEY_FAST_AFTER  5       /* a held arrow (UI_KEY_REPEAT) takes the row's big step after this many repeats */

/* Everything the drawing reads that comes from the receiver or from timers. ui_tick compares it with
 * the copy taken at the last ui_draw to decide whether the picture changed; fields that are not on
 * screen in the current state are left at zero so they cause no redraws. */
typedef struct {
    int state;
    int khz;
    int nosig, nosig_secs;
    int banner;
    int cn, antenna, pal;
    int rec, rec_secs;
    int start_step;
    int searching, done, total, search_khz, n_found, phase;
    struct { int khz, cn_db, pal, has_picture; } found[8];
    unsigned char level[96];
    int dvr_free_mb, temp_c, radio_temp_c;
    char radio_image[48], version[40];
    int hd_armed;
    int share_a, drops, lock_secs, locked;
    int del_armed;
    int pl_bar, pl_paused, pl_secs, pl_total;
    int rl_msg, rec_mark;
    int heat, heat_c, heat_mhz;        /* the heat mark (live view): shown; SoC temperature; the CPU clock's cap (0 = not capped) */
    int out_w, out_h, out_mhz, oc_active, oc_secs, out_msg;
    int ht_active, ht_i, ht_n, ht_secs, ht_w, ht_h, ht_mhz, ht_msg;   /* HDMI test: the mode tried, its place, seconds left; the outcome */
    char screen_name[24], screen_why[128];
    char display_hint[96];
    char antenna_hint[96];
    int diag; char diag_msg[64];
    int slot_msg;
} ui_view_t;

struct ui {
    ui_ops_t ops;
    void *user;
    char *path;
    osd_t *osd;

    int val[UI_SET_COUNT];
    int pref_band, pref_ch;            /* the table cell the user picked (frequencies repeat across bands) */
    int save_pending;
    unsigned change_ms;

    int clock_ok;
    unsigned now, start_ms;
    int state;

    /* receiver state */
    ui_state_t st;
    int have_st;
    char radio_image[48], version[40];

    /* live view */
    unsigned banner_until;
    int banner_on;                     /* banner_until is meaningful */
    int was_locked, nosig_shown;
    int heat_on;                       /* the heat mark's state (hysteresis, ui_build_view) */
    unsigned lost_since;
    int cn_shown;
    unsigned cn_ms;
    int drops;
    unsigned lock_since, ms_a, ms_b, last_tick;
    int prev_khz;

    /* channel panel */
    int pc_row, pc_col, pc_btn;        /* pc_row 0..10 grid, 11 = buttons */
    int pc_fresh;                      /* panel just opened, cursor not yet in the grid: UP enters at the tuned cell */
    int freq_edit, freq_edit_mhz;
    unsigned char levels[96];          /* from the last search, for the grid bars */

    /* menu */
    int adv_toggle;                    /* ui_set_advanced_toggle: 1 = UI_SET_ADVANCED decides which rows show */
    int tab, sel[UI_NTABS];
    int editing, edit_old, edit_old_band, edit_old_ch;
    int details;
    int hd_armed;
    unsigned hd_until;

    /* search */
    int s_phase, s_saw, s_sel, s_sel_khz, s_old_khz;
    unsigned s_nothing_until;

    /* recordings (read only when the screen opens, when st.rec_changed moves, or after a delete) */
    ui_rec_info_t *recs;
    int nrecs, recs_cap;
    int rec_n;                         /* count for the menu row, -1 = not read yet */
    int rec_changed_seen, rec_stale;
    int rl_sel, rl_first;
    int del_armed;
    unsigned del_until;

    /* player */
    ui_rec_info_t pl_info;
    int pl_saw, pl_paused, pl_last_st_paused;
    unsigned pl_bar_until, pl_start;
    int rl_msg;                        /* "CANNOT PLAY THIS FILE" on the list */
    unsigned rl_msg_until;

    /* display modes (read on the first tick and when st.out_modes_gen moves) */
    ui_out_mode_t modes[UI_OUT_MAX_MODES];
    int nmodes, modes_read, modes_gen_seen;
    int oe_w, oe_h, oe_mhz;            /* candidate while a Resolution / Refresh rate row is edited */
    int oc_active;                     /* "Keep this display mode?" box */
    unsigned oc_until;
    int oc_new[3], oc_old[3];
    int out_msg;                       /* "this mode could not be set" in the help line */
    unsigned out_msg_until;
    /* SIGNAL > HDMI test: the receiver's modes, best first (ops->out_candidates), one at a time for OUT_CONFIRM_MS */
    ui_out_mode_t ht_list[HT_MAX];
    int ht_active, ht_n, ht_i, ht_old[3];
    int ht_msg;                        /* in the help line for MSG_MS: 1 kept, 2 none kept (the one before is back), 3 none to try */
    unsigned ht_until, ht_msg_until;
    char screen_name[24], screen_why[128];   /* copies of st.screen_name / screen_why */
    char display_hint[96];
    char antenna_hint[96];
    char diag_msg[64];                 /* copy of st.diag_msg */
    ui_slots_t slots;                  /* picture presets (saved with the settings) */
    int slot_msg;                      /* 1 saved, 2 loaded, 3 empty, 4 goggle look set: shown in the row for MSG_MS */
    unsigned slot_msg_until;
    int key_rep, key_run;              /* the key being handled is a repeat (UI_KEY_REPEAT); repeats in a row */

    ui_view_t v, drawn;
    int dirty;

    /* look */
    ui_theme_t theme;                  /* strings point to the buffers below */
    char th_product[64], th_product_uc[64], th_title[64], th_tagline[64];
};

void ui_build_view(ui_t *ui);
void ui_render(ui_t *ui, ui_surface_t *dst);     /* ui_draw.c */

/* helpers shared with ui_draw.c */
int  ui_cur_khz(const ui_t *ui);
int  ui_cur_channel(const ui_t *ui, int khz, int *band, int *ch);  /* 1 if on the table */
int  ui_row_selectable(const ui_row_t *r);
int  ui_row_visible(const ui_t *ui, const ui_row_t *r);   /* 0: its feature is absent, or an advanced row in the basic menu */
int  ui_menu_basic(const ui_t *ui);                       /* 1: the basic menu (the toggle on, Advanced settings OFF) */
int  ui_rows_any(const ui_t *ui, const ui_row_t *rows, int n);   /* 1: one of these rows can be selected and shows */
int  ui_tab_visible(const ui_t *ui, int tab);             /* 0: no row of the tab shows (the tab bar leaves it out) */

/* display modes (ui.c) */
int  out_res_list(const ui_t *ui, int *w, int *h);              /* distinct WxH, largest first */
int  out_rate_list(const ui_t *ui, int w, int h, int *mhz);     /* rates at WxH (0x0 = the one in use), ascending */
void out_effective(const ui_t *ui, int *w, int *h, int *mhz);   /* stored mode, AUTO where the display lacks it */
void out_res_label(int w, int h, char *buf, int n);             /* "2560x1440", "AUTO" */
void out_rate_label(int mhz, char *buf, int n);                 /* "60 Hz", "59.94 Hz", "AUTO" */

/* help line (ui_draw.c) */
const char *ui_help_text(const ui_t *ui, const ui_row_t *r, char *buf, int n);
int  ui_help_lines(ui_t *ui, int screen_h, const char *help);   /* lines needed; the menu has room for 2 */
void ui_chan_id(const ui_t *ui, int khz, char *buf, int n);       /* "F1", or "5741" off the table */

#endif
