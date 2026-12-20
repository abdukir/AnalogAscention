/* SPDX-License-Identifier: GPL-3.0-or-later */
/* SIGNAL > RECEPTION > Antennas (SELECT / FUSION): where the row is, when it shows, its key, values and default, and
 * the settings file (a file without the key: SELECT; FUSION kept; an unknown value: SELECT).
 *   fusion_row_test        prints each failed check, exit 1 when one fails */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "ui_internal.h"

static int checks, failed;
#define CHECK(c, ...) do { checks++; if (!(c)) { failed++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static int last_id = -1, last_v = -1;
static void op_tune(void *u, int khz) { (void)u; (void)khz; }
static void op_setting(void *u, int id, int v) { (void)u; if (id == UI_SET_FUSION) { last_id = id; last_v = v; } }
static void op_action(void *u, int id) { (void)u; (void)id; }
static const ui_ops_t ops = {.tune = op_tune, .setting = op_setting, .action = op_action};
static void write_settings(const char *path, const char *body) { FILE *f = fopen(path, "w"); fputs(body, f); fclose(f); }
static int file_has(const char *path, const char *line)
{
    FILE *f = fopen(path, "r"); char ln[256]; int hit = 0;
    if (!f) return 0;
    while (fgets(ln, sizeof ln, f)) if (!strncmp(ln, line, strlen(line))) hit = 1;
    fclose(f); return hit;
}

int main(void)
{
    char path[64]; snprintf(path, sizeof path, "/tmp/aa_fusion_row_test_%d.conf", (int)getpid());
    /* the row: SIGNAL, right after Diversity, a setting row */
    int at = -1, div = -1;
    const ui_row_t *row = NULL;
    for (int i = 0; i < ui_tabs[2].nrows; i++) {
        if (ui_tabs[2].rows[i].kind != ROW_SET) continue;
        if (ui_tabs[2].rows[i].id == UI_SET_DIVERSITY) div = i;
        if (ui_tabs[2].rows[i].id == UI_SET_FUSION) { at = i; row = &ui_tabs[2].rows[i]; }
    }
    CHECK(at >= 0 && div >= 0 && at == div + 1, "Antennas in SIGNAL right after Diversity (row %d, Diversity %d)", at, div);
    CHECK(row && !strcmp(row->label, "Antennas") && row->help && strstr(row->help, "FUSION") && strstr(row->help, "Restarts"), "named Antennas, the help names FUSION and the restart");
    /* key, values, default */
    const ui_setdesc_t *d = &ui_setdesc[UI_SET_FUSION];
    CHECK(!strcmp(ui_setting_key(UI_SET_FUSION), "fusion"), "key fusion");
    CHECK(d->def == 0 && d->nchoices == 2 && d->choices[0].value == 0 && !strcmp(d->choices[0].label, "SELECT") && d->choices[1].value == 1 && !strcmp(d->choices[1].label, "FUSION"),
          "SELECT (0, the default) and FUSION (1)");
    CHECK(set_valid(UI_SET_FUSION, 0) && set_valid(UI_SET_FUSION, 1) && !set_valid(UI_SET_FUSION, 2) && !set_valid(UI_SET_FUSION, -1), "only 0 and 1 valid");
    CHECK(set_step(UI_SET_FUSION, 0, 0) == 1 && set_step(UI_SET_FUSION, 1, 1) == 0, "DOWN from SELECT: FUSION; UP from FUSION: SELECT");
    /* shown only where the state says it can be (the DMA path, the pair stream built in, its radio image installed) */
    write_settings(path, "settings_version: 9\n");
    ui_t *ui = ui_new(&ops, NULL, path);
    ui_state_t st; memset(&st, 0, sizeof st); st.khz = 5740000;
    ui_tick(ui, &st, 100);
    CHECK(row && !ui_row_visible(ui, row), "hidden without can_fusion");
    st.can_fusion = 1; ui_tick(ui, &st, 200);
    CHECK(row && ui_row_visible(ui, row), "shown with can_fusion");
    CHECK(ui_get(ui, UI_SET_FUSION) == 0, "a file without fusion: SELECT");
    ui_free(ui);
    /* the settings file: FUSION kept, an unknown value is SELECT; the key written back */
    write_settings(path, "settings_version: 9\nfusion: 1\n");
    ui = ui_new(&ops, NULL, path); memset(&st, 0, sizeof st); ui_tick(ui, &st, 100);
    CHECK(ui_get(ui, UI_SET_FUSION) == 1, "fusion: 1 read as FUSION");
    ui_free(ui);
    write_settings(path, "settings_version: 9\nfusion: 7\n");
    ui = ui_new(&ops, NULL, path); memset(&st, 0, sizeof st); ui_tick(ui, &st, 100);
    CHECK(ui_get(ui, UI_SET_FUSION) == 0, "fusion: 7 (unknown) read as SELECT");
    ui_free(ui);
    {   int v[UI_SET_COUNT]; for (int i = 0; i < UI_SET_COUNT; i++) v[i] = ui_setdesc[i].def;
        v[UI_SET_FUSION] = 1;
        CHECK(set_save(path, v, NULL) == 0 && file_has(path, "fusion: 1") && file_has(path, "settings_version: 10"), "saved as fusion: 1, settings version 10 (the Level colour fix's default)");
        int w[UI_SET_COUNT]; for (int i = 0; i < UI_SET_COUNT; i++) w[i] = ui_setdesc[i].def;
        CHECK(set_load(path, w, NULL) == 0 && w[UI_SET_FUSION] == 1, "and read back"); }
    unlink(path);
    printf("fusion_row_test: %d checks, %d failed\n", checks, failed);
    return failed != 0;
}
