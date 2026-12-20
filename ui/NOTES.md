# AnalogAscention UI library: notes

## Build and test

    bash ui/build.sh [OUTDIR]

`build.sh` does four things:
1. builds `build/ui_test` for x86-64 (gcc, `-std=c11 -O2 -Wall -Wextra`);
2. compiles the library for aarch64 (`build/arm/*.o`, `build/arm/libaaui.a`) and an aarch64 `ui_test`;
3. runs `build/ui_test OUTDIR test_ref_hashes.txt` (OUTDIR defaults to `./out`): behaviour checks,
   PNG renders, draw timings, theme checks. It also checks that every default-look render is
   pixel-identical to `test_ref_hashes.txt` (FNV-1a hashes of the UI surface, 84 renders);
4. if `qemu-aarch64-static` is installed, runs the aarch64 `ui_test` too (renders go to `build/out_arm`).

It also builds and runs `safe_test` (ESC held for 10 s) and `ui_adv_test` (SYSTEM > Advanced settings, below): the
basic menu's rows on every tab, the advanced menu against the menu before, the cursor never on a hidden row, hidden
values kept and acting, the settings file (a beta9 file, round trip), and 30 renders of both menus checked against
`test_adv_hashes.txt` (PNGs in OUTDIR: `*_basic_*`, `*_advanced_*`).

## Basic and advanced menu (SYSTEM > Advanced settings)

Every menu row carries a level, the last field of its `ui_row_t` in `ui.c`: `LV_BASIC` (an everyday pilot's row) or
`LV_ADV` (radio, decoder and picture fine-tuning, test tools). A new row names its level there; that is all.
`ui_set_advanced_toggle(ui, 1)`, which the receiver calls once after `ui_new` (`app/main.c`), shows the row
SYSTEM > Advanced settings (`UI_SET_ADVANCED`, key `advanced_settings`, default OFF) and, while it is OFF, hides the
`LV_ADV` rows, a section header with no row left under it, and a tab with no row left (none today). Without the call
(the library's default, and what `ui_test.c` draws and checks against `test_ref_hashes.txt`) every row shows and the
Advanced settings row does not: the menu as before. Hidden rows keep their stored values, `ops->setting` still gets
them at `ui_new`, Reset picture and Goggle look still set every picture row; the cursor skips hidden rows the same way
it skips rows of absent features (`ui_row_visible`), so wrap-around, tabs and the help line need nothing else.

`check_asan.sh` runs the test again under AddressSanitizer and UBSan.

To link into the receiver, compile `ui.c ui_draw.c osd.c settings.c chan.c stbtt_impl.c` (or link
`libaaui.a`) and add `-lm`. Include `ui.h` only. Needs nothing besides libc and libm, starts no threads.

`test_ref_hashes.txt` was made from the library as it was before themes were added. If the
default look is changed on purpose, copy `OUTDIR/render_hashes.txt` over it after checking the PNGs.

Result of the last run (an x86-64 desktop PC, Linux):
- 546 checks, 0 failed, on x86-64. The same 546 checks pass for the aarch64 build under qemu-user,
  including the 84 default-look hashes, so the aarch64 renders are pixel-identical too.
- No compiler warnings on either architecture. ASan and UBSan report nothing.
- Full `ui_draw` with the glyph cache warm: 0.05 to 0.58 ms at 1280x720 and 0.13 to 1.26 ms at
  1920x1080 before themes. The run after themes measured 0.11 to 1.1 ms and 0.12 to 2.4 ms; that
  run was noisy (two near-identical channel-panel scenes differed by 50%), so a real slowdown is not established. The channel panel is the slowest screen. The first draw of a screen with an empty
  glyph cache takes at most 0.98 ms at 720p and 2.6 ms at 1080p (the start screen, which has 84 px
  text). `ui_draw` makes no heap allocations once its glyphs are cached; the test checks this with
  mallinfo2. Across a whole session the cache holds about 1200 glyphs in 256 KiB (720p) or 512 KiB
  (1080p) and never flushes.

## Files

| file | what |
|---|---|
| `ui.h` | public API: the requested names plus a few extras (`ui_screen`, `ui_picture_visible`, `ui_save_now`, `ui_setting_key`, `ui_band_letter`, `UI_AUTO`, `UI_FREQ_MIN/MAX_MHZ`, the action ids) and the theme API (`ui_theme_t`, `ui_theme_default`, `ui_set_theme`, `ui_get_theme`) |
| `ui_internal.h` | the `struct ui`, menu row and setting descriptor types, the view snapshot |
| `ui.c` | the menu map (tabs, rows, help lines), the state machine, keys, `ui_tick`, and the view snapshot used to decide when to redraw |
| `ui_draw.c` | every screen, laid out in design units (1280x720) and scaled by s = h/720; the default theme and `ui_set_theme` |
| `osd.c/.h` | software drawing on ARGB8888 premultiplied: source-over fills, inner outlines, clipping, UTF-8 text through stb_truetype with a glyph cache (font x pixel size x 4 sub-pixel x positions x codepoint, held in an arena of 256 KiB blocks), text measurement |
| `settings.c` | setting descriptors (default, range or choice list, name, file key) and the settings file ("key: value" lines, written to `path.tmp`, then fsync, then rename) |
| `chan.c` | the 11 x 8 channel table as in QuickPanel.dc.html |
| `stbtt_impl.c` | the stb_truetype implementation unit |
| `font/` | `ChakraPetch-SemiBold.ttf` and `ChakraPetch-Bold.ttf` (google/fonts, ofl/chakrapetch), `OFL-ChakraPetch.txt` (the font licence), `gen_font.py` (writes `font_data.h`), and `font_data.h` (both TTFs as C arrays, about 157 KB of binary) |
| `third_party/` | `stb_truetype.h` v1.28 (nothings/stb master), `stb_image_write.h` v1.16 (from the nothings/stb repository, used only by `ui_test.c`), `LICENSE-stb.txt` |
| `ui_test.c` | the test program (white-box: it includes `ui_internal.h`) |
| `test_ref_hashes.txt` | reference hashes of the 50 default-look renders |
| `build.sh`, `check_asan.sh` | build scripts |
| `out/` | renders from the last run (scenes 24–31 are the recordings and player screens, 32–33 the REC mark, 34 the play-failure message, 35 the panel just opened, 36–40 the display-mode rows, edit, confirm box, Signal details and the Refresh Sync help): `WxH_NN_scene.png`, 34 scenes at 1280x720 and 1920x1080, 4 at 1024x600; `1280x720_theme2_*.png` in the test theme; `render_hashes.txt` |

## Themes

Everything that defines the look is data in a `ui_theme_t`:
- the colours: ground, panel, selected row, text, data, accent, quiet, dim, cell, warning, weak
  signal, NO SIGNAL background, REC square and REC text;
- the two faces as TTF data (NULL means the built-in Chakra Petch);
- the accent bar height, the selection outline and the border thickness;
- the product name, the start-screen title and the tagline.

`ui_theme_default()` is the fpvOS look and renders bit-identically to the library before themes
existed. `ui_set_theme(ui, &t)` copies the theme (strings included), clears the glyph cache when a
face changes and makes the next `ui_tick` return 1. `ui_set_theme(ui, NULL)` goes back to the
default. The menu side (left/right) is still a setting, not part of the theme.

    ui_theme_t t = *ui_theme_default();        /* start from the default, change what differs */
    t.ground = 0xFF121214; t.panel = 0xF2121214; t.sel = 0xF7303036;
    t.text = 0xFFF2F2EE; t.data = 0xFFF2F2EE; t.accent = 0xFFF5C400;
    t.quiet = 0xFFA9A9B0; t.dim = 0x47A9A9B0; t.cell = 0x1AA9A9B0;
    t.font_regular = my_ttf; t.font_regular_size = my_ttf_len;   /* optional, used in place */
    t.accent_bar = 4;
    t.product = "SkyView";                       /* menu title and search footer show SKYVIEW */
    t.tagline = "Analog video receiver";
    ui_set_theme(ui, &t);

Limits:
- Colours are straight ARGB (alpha in the top byte; the library premultiplies them).
- Text on key chips uses `ground` on a `text` background. NO SIGNAL uses `text` on `alarm`.
- Spacing is computed from Chakra Petch's metrics, so a different font will sit slightly higher or
  lower than intended, and its widths are measured as usual.
- The layout does not move with `accent_bar`: the bar is drawn inside the top padding.
- Words other than the product name and tagline (labels, help lines) are not part of the theme.

## Recordings and player

The interface is the one fixed by the application: `ui_rec_info_t`, five callbacks appended to
`ui_ops_t` (`rec_count`, `rec_info`, `rec_play`, `rec_delete`, `player`), five fields appended to
`ui_state_t` (`playing`, `play_paused`, `play_seconds`, `play_total_seconds`, `rec_changed`),
`enum ui_player_cmd`, and `UI_SCREEN_RECORDINGS` / `UI_SCREEN_PLAYER` at the end of `enum ui_screen`.

Existing positional initialisers such as `ui_ops_t ops = { tune, setting, action };` still compile,
and the new callbacks are NULL. But gcc's `-Wextra` (`-Wmissing-field-initializers`) warns about
them. Designated initialisers (`.tune = ...`) do not warn; `ui_test.c` uses them.

- **The Recordings row.** It is the second row of the DVR tab and is hidden unless both
  `rec_count` and `rec_info` are set. Hidden rows are skipped by UP/DOWN and take no space. The
  value reads "12 FILES · OK: OPEN". The count comes from one `rec_count` call when the menu is
  opened from the channel panel, or when `rec_changed` moves while the menu is up. OK opens the
  RECORDINGS screen.
- **The RECORDINGS screen.** It is the channel panel's panel: same width, same edge (it follows
  the Menu side setting), the live picture on the other side, and NO SIGNAL in the free part as
  with the panel.
  - The header reads "RECORDINGS". On the right it shows "n FILES", or REC mm:ss while recording.
  - Above the list are the column labels DATE / LENGTH / SIZE. There are 10 rows of 50 px, the
    newest first. Each row shows "26 NOV 14:03" (from `mtime`, taken as UTC with no time-zone
    conversion and no year), the length "2:14", and the size "38 MB" or "1.2 GB".
  - With more than 10 recordings, a 4 px scroll indicator runs at the right of the list.
  - The selected file's name shows in a box at the bottom of the free part of the picture, like
    the panel's cursor box. That box is an addition.
  - With no recordings it shows "NO RECORDINGS YET", and only ESC is hinted.
- **Keys on the RECORDINGS screen.**
  - UP/DOWN move and stop at the ends; the list scrolls a row at a time.
  - OK calls `rec_play(index)`, where the index is the position in the list as read (newest = 0).
    `rec_play` returns int: 0 means started, and the PLAYER screen opens. Non-zero means failed:
    the UI stays on the list and shows "CANNOT PLAY THIS FILE" in the warning colour above the
    footer for 3 s.
  - If `rec_play` returned 0 but `st->playing` never becomes 1 within 3 s, the UI sends
    `UI_PLAYER_STOP`, returns to the list on the same row, and shows the same message.
  - REC asks first: the row shows "PRESS REC AGAIN TO DELETE" in the warning colour. A second REC
    within 5 s calls `rec_delete(index)` and re-reads the list; the cursor stays on the same
    position, or moves up at the end of the list.
  - Any other key cancels the question. ESC only cancels when the question is up; otherwise it
    goes back to the menu.
  - The footer shows a red "REC" chip with "DELETE, NOT RECORD". While the question is up it
    shows "REC AGAIN: DELETE FOR GOOD" and "ESC KEEP IT".
  - If `rec_play` or `rec_delete` is NULL, that key does nothing and its hint is left out.
- **When the list is read.** `rec_count` + `rec_info` for every entry are called only when the
  screen opens, when `st->rec_changed` changes while the screen is up, and after a delete. A
  change seen in other states marks the list stale; it is re-read when the list comes back from
  the player. At most 2000 entries are read. The array is allocated (realloc) only on those
  reads, never per frame or per tick.
- **The PLAYER screen.** A bar in the banner's place and style: 912 wide, 28 above the bottom,
  accent bar on top.
  - First row: a play triangle (an anti-aliased triangle, new `osd_triangle_right`) or two pause
    bars, the file's date and time, "0:42 / 2:14" (`play_seconds` / `play_total_seconds`; the
    total falls back to the file's `seconds`), and right-aligned hints: OK PAUSE (OK PLAY while
    paused), LEFT / RIGHT 10 s, ESC BACK.
  - Second row: a progress track.
  - The bar shows for 4 s after entering and after any key, and stays while paused. Otherwise
    nothing is drawn.
  - Time changes do not cause redraws while the bar is hidden.
- **Keys on the PLAYER screen.**
  - OK sends PAUSE 1 or 0. The library keeps its own pause state, which follows `play_paused`
    whenever the receiver changes it.
  - LEFT/RIGHT seek -10/+10 s, UP/DOWN seek +60/-60 s (one call per key, so held keys keep
    seeking). REC does nothing.
  - ESC sends STOP and returns to the list with the same row.
  - When `st->playing` goes from 1 to 0 by itself (end of file), the UI returns to the list
    without sending STOP. As with the search, the end is detected only after `playing = 1` has
    been seen once. If it never starts, the 3 s timeout above applies.
- **No live-view overlays while playing.** NO SIGNAL and the channel banner are never drawn on the
  PLAYER screen. Channel changes are not turned into banners and lock losses are not counted as
  drops while playing. Lock tracking itself continues, so the list shows NO SIGNAL again at once
  when the live radio has none.
- `ui_picture_visible()` returns 1 on the player screen (the UI does not cover the picture; what
  the picture is, is the receiver's business).

## Display mode (Resolution, Refresh rate, Refresh Sync)

**Rows.** The SIGNAL tab has an OUTPUT header (shown only with the ops below) over Display,
Resolution, Refresh rate and Refresh Sync, then Signal details.
- Resolution and Refresh rate are hidden unless both `ops->out_modes` and `ops->out_apply` are
  set.
- Refresh Sync (`UI_SET_VSYNC_LOCK`, key `vsync_lock`, OFF/ON, default ON since settings version 7;
  a version-6 file's OFF is read as ON) is hidden unless
  `st->can_vsync_lock` is 1. It is reported through `ops->setting` like the other settings.
- `st->display_hint` (NULL or "" = none) is drawn as one quiet line under the Display row. The row
  grows by 20 px for it.

**Mode list.** `ops->out_modes(user, list, UI_OUT_MAX_MODES)` fills every valid w x h x millihz
combination. It is called on the first `ui_tick` and whenever `st->out_modes_gen` changes; never
per tick.
- Resolution lists AUTO, then the distinct WxH, largest area first, at most 8.
- Refresh rate lists AUTO, then the rates offered at the chosen resolution, ascending. AUTO's
  rates are the ones offered at the resolution in use (`st->out_w` x `st->out_h`).
- Rates are equal within 20 mHz. A rate label shows two decimals only when the rate is not a whole
  number: "59.94 Hz", "60 Hz".
- AUTO rows show what AUTO is now: "AUTO · 1920x1080", "AUTO · 59.94 Hz" (from `st->out_*`).
  Signal details gets an OUTPUT line with the mode in use when `st->out_w` > 0.

**Stored mode.** Settings keys `out_w`, `out_h`, `out_millihz` (0 = auto), ids `UI_SET_OUT_W`,
`UI_SET_OUT_H`, `UI_SET_OUT_MILLIHZ`. They are never sent through `ops->setting`.
- The effective mode is the stored one where the display offers it: a stored resolution the
  display lacks makes the whole mode AUTO; a stored rate not offered at the resolution makes the
  rate AUTO. The stored values themselves are not changed.
- After every list read the UI calls `ops->out_apply` once with the effective mode, including
  0,0,0, so a display that comes back gets its stored mode again. The application should skip the
  call if that mode is already in use.

**Changing it.** OK on Resolution or Refresh rate opens the row's editor. UP/DOWN choose and
nothing is applied yet. Changing the resolution drops the candidate rate to AUTO if the new
resolution does not offer it. ESC leaves without applying.
- OK calls `out_apply(new)`.
  - If it fails (non-zero): the old mode is applied again, and the help line says "That display
    mode could not be set; the screen stays as it was." for 3 s.
  - If it succeeds: a centred box asks "Keep this display mode?" with the new mode and "Reverting
    in N s".
- In the box, only OK and ESC do anything:
  - OK stores the mode (and the settings file is written 2 s later).
  - ESC, or 10 s without OK, calls `out_apply(old)` and keeps the stored values.
- If the mode list changes while the box is up, the box is dropped and the stored mode is applied
  (as after any list read).
- Choosing the mode that is already effective just closes the editor.

**Screen size.** `ui_draw` lays out for whatever surface it is given, so a new mode needs no
resize call. The menu buffer may be smaller than the mode (scaled by the display hardware).
`ui_invalidate(ui)` makes the next `ui_tick` return 1 (e.g. right after the buffer size changed).

**Not policed.** Rates that make no sense with LOWEST DELAY are not blocked; the application
explains through `display_hint`.

## How the receiver drives it

- Call `ui_key()` for each key press (with auto-repeat already applied). Call `ui_tick()` regularly,
  for example every 50 ms. When `ui_tick` returns 1, call `ui_draw()` into the back buffer and flip.
- A new picture is needed only when something visible changed. Values that are not on screen
  (signal strength with the banner hidden, the recording time, and so on) do not trigger a redraw.
  The dB readout updates at most 4 times a second. Clocks shown on screen (REC time, NO SIGNAL
  seconds) cause at most one redraw a second.
- `ui_new` calls `ops->setting` once for every saved setting except the frequency, then calls
  `ops->tune` once with the saved frequency.
- `ops->tune` is called on every UI-initiated tune. The library then shows the new frequency at
  once. If the receiver reports a different `st->khz` on the next tick, more than 3.5 MHz away,
  the receiver's value is shown instead.
- The search screen appears as soon as the library calls `UI_ACT_SEARCH_START`. The library treats
  the search as finished only after it has seen `st->searching == 1` at least once and then
  `st->searching == 0`. The receiver should therefore set `searching = 1` on the next tick after the
  start. If it never does, the screen shows STARTING until ESC is pressed.

## Deviations from the design and decisions the design leaves open

Layout and look
- LOOK A ("fpvos") is the built-in theme; other looks come from `ui_set_theme`. "Look" in SYSTEM
  is a fixed row showing FPVOS and cannot be edited (it does not switch themes).
- Weight 500 is drawn with SemiBold. Weight 700 (titles, tabs, the edit-row label, key chips, NO
  SIGNAL) is drawn with Chakra Petch Bold, since that cost only one extra embedded TTF. Coverage
  gets a slight gamma (^0.8) so the text weight comes closer to a browser render.
- Layout positions were taken from the CSS (line-height normal = 1.3 em from the font's typo
  metrics). They were checked against headless-Edge screenshots of the design HTML with the same
  TTFs and agree to within 1 to 2 px. Those reference screenshots were not kept in
  this directory.
- Start screen: the full screen is filled with the ground colour, with a 3 px accent bar at the top
  and the text block placed 64 px inside the 4:3 picture area, centred vertically. The colour-bar
  strip and the caption "SHOWN FOR TWO SECONDS ..." were left out (no colour bars in look A; the
  caption is a design note). The progress bar fills over the 2 s in 10 steps. Version line:
  "version <st->version>" (the owner asked for no personal credit on screen).
- Where text in the design overflows, it now always fits: wide text first loses its letter spacing
  and then shrinks. This covers the "BOSCAM A" band names, which wrap in the design, and the
  "FREQUENCY 5740 MHz" button. The channel panel legend reads "LAST SEARCH" instead of "FOUND IN
  LAST SEARCH" when the full text does not fit (it fits at 1024x600, not at 720p or 1080p).
- Menu: in PICTURE edit mode the design's footer would run off the bottom of the screen. To fit,
  the space is taken first from the header rows (30 down to 24 px), then from the gap above the
  footer, then from the footer's bottom padding (16 down to 10). Only after that do the rows scroll.
- Menu headers added beyond the design's "SCREEN": CHANNEL tab "SEARCH" (before Auto search) and
  "VIDEO" (before Standard); SIGNAL tab "ON SCREEN" (before Banner); SYSTEM tab "INFO" (before
  About). The rows keep the MenuMap order.
- Footer hints in the menu change with context. While editing they show UP/DOWN CHANGE, OK KEEP,
  ESC UNDO (for Frequency: UP/DOWN 1 MHz, LEFT/RIGHT 10 MHz). Otherwise they show LEFT/RIGHT TAB,
  OK EDIT or OK RUN (left out on info rows), ESC BACK. The design shows only the second set.
- A selected row that is not being edited gets the selected background and the 3 px accent outline
  at the normal 36 px height. The design only shows the edit state.
- The Band value reads "F · FATSHARK"; MenuMap shows only "F".
- Recording indicator: the channel panel header shows "REC mm:ss" in place of "88 CH", and the menu
  title row shows it left of the channel.
- Starting or stopping a recording always shows the banner for 4 s, whatever the Banner setting
  says. That covers REC in any state, the DVR Record row, and an edge of `st->recording` reported
  by the receiver. The banner is only drawn in live view, so after a menu start it is seen if live
  view is back within the 4 s.
- While recording, when the banner is not showing, live view shows a REC mark at the top right of
  the 4:3 picture, 24 px in from the corner: the red square and "REC mm:ss" from the banner, on a
  small panel-coloured box so that it reads over any picture. It redraws once a second for the
  clock.
- Setting "Recording mark" (`UI_SET_REC_MARK`, key `rec_mark`, ON/OFF, default ON, the last
  setting id and the last row of the DVR tab) turns the mark off for a clean picture. It is at the
  end of the tab so that the rows above it do not move. The two pinned DVR-tab renders
  (16_menu_dvr, 24_menu_dvr_recordings, both sizes) changed only inside the new row; checked with
  an image diff.
- Channel panel cursor box, when the cursor is on a button: SEARCH 88 CH (or 48 CH) and OK: START /
  FREQ <MHz> and OK: EDIT or OK: TUNE / MENU and OK: OPEN. While the frequency is being edited, the
  FREQUENCY button reads "SET 5742 MHz" in the accent colour.
- Level bars in the grid come from the last search. They are shown only for levels of 20 or more,
  so the noise floor does not light every cell. They are kept in memory only and are cleared when a
  new search starts.
- Search graph colours: accent for a channel whose frequency is in the results with a picture,
  white for level 20 or more, quiet otherwise, dim at 3% height for channels not scanned yet.
  "ALSO HEARD ON" lists up to 3 other table channels within ±10 MHz of the result with level 20 or
  more, strongest first. Header text: "CHECKING R3 · 5732 MHz" while running, then "DONE · n WITH A
  PICTURE", or in warning yellow "NO PICTURE FOUND · BACK TO F1". The list title is "FOUND SO FAR"
  while running and "FOUND" afterwards. At most 5 cards are visible; the list scrolls with the
  selection.
- NO SIGNAL marker in the channel panel and the menu: it is centred in the part of the picture the
  panel leaves free and narrowed to fit, with a maximum width of 480. In live view it sits where the
  design puts it.
- Signal bars: segment i lights at 6 + 3·(i+1) dB, so 31 dB lights 8 as in the design. Below 9 dB
  the first segment is drawn red, as in NoSignal.dc.html.
- Screen sizes: s = h/720, and the 4:3 picture is centred. The menu and channel panel sit at the
  screen edge; the banner, NO SIGNAL marker and cursor box sit relative to the picture. The search
  and start screens use a 1280-design-unit frame centred on the screen. On screens narrower than
  16:9 that frame and the panels would be clipped or overlap; only 16:9 and 1024x600 were rendered.

Behaviour
- Any key on the start screen ends it and is then handled as in live view. So OK opens the channel
  panel and REC toggles recording.
- In live view the arrows change nothing but bring the banner up for 4 s (unless Banner is OFF),
  since the banner shows "after a key press in live view".
- Banner OFF suppresses only the automatic banner. ESC still shows it for 4 s, and so does
  starting or stopping a recording (see above). The test sets Banner OFF through the menu keys and
  checks that a channel change and the arrows show nothing, that ESC shows the banner (also in the
  drawn pixels), and that it is gone 4 s later. ALWAYS keeps it up
  in live view. While NO SIGNAL is shown in live view, the banner also stays up in its no-signal
  variant, as in NoSignal.dc.html: signal readout, REC with KEEPS RECORDING or PAUSED, and the hint
  "OK CHANNELS · SEARCH". Banner OFF suppresses this too.
- Banner triggers: a UI tune, a change in the frequency the receiver reports (changes within 3.5 MHz
  of the requested frequency are ignored, so AUTO fine-tune drift does not trigger it), and the lock
  returning after NO SIGNAL was shown.
- NO SIGNAL: shown when `st->locked == 0` for more than 0.5 s, in LIVE, CHANNELS and MENU. It is
  not shown on the start or search screens, which cover the picture. The timer reads m:ss.
- Channel panel (owner's request): opened from live view, the cursor starts on the FREQUENCY button
  below the grid, never on a cell. A stray key cannot change the channel or the picture: OK there
  only opens the frequency editor (tuning needs a second OK), and LEFT/RIGHT only move along the
  buttons. AUTO SEARCH was not chosen as the start because one OK there turns the picture off for
  the search. The tuned channel keeps its own marking in the grid (data-coloured number and dot).
  The first UP after opening enters the grid on the tuned cell, so the channel next to it is UP +
  LEFT/RIGHT (then OK). Off the table, that UP goes to the bottom band. Once the cursor has been in
  the grid, UP from the buttons goes to the bottom band as before. Coming back from the menu with
  ESC, the cursor stays on MENU. UP from band A goes to the buttons and DOWN from the buttons goes
  to band A (wrap).
- Opening the menu: any tab whose remembered row is Auto search or Reset picture (one OK changes
  the picture there) is put back on its first row. All other rows, including each tab's first row
  (Band, Brightness, Gain or Antenna, Record, Back to HD), need two keys before the channel or the
  picture changes. Record on the DVR tab starts a recording with one OK, but that changes neither
  the picture nor the channel, so it is left as the first row.
  LEFT/RIGHT stop at channel 1 and 8, and at the first and last button. Going down from a cell to
  the buttons picks button col*3/8.
- FREQUENCY editor in the panel: range 4900 to 6000 MHz. OK tunes and leaves the editor; ESC
  leaves without tuning.
- Frequencies repeat across bands (for example F8 = R7 = 5880). The library remembers the cell the
  user picked: settings "band" and "channel" are saved but never reported through ops->setting. The
  panel, banner and `ui_get(UI_SET_BAND/CHANNEL)` show that cell; otherwise the first match in
  table order wins. `ui_get` returns -1 for both when the frequency is not on the table.
- Menu value stepping: UP always moves to the value drawn above the current one. For numbers, the
  higher value is drawn above; AUTO sits below the minimum (Fine tune: AUTO, -3 … +3; Gain: AUTO,
  1 … 10). Numbers stop at the ends. Choice lists are drawn in MenuMap order and wrap round, so
  Aspect shows ZOOM above 4:3 and 16:9 below it, as in Menu.dc.html. Two-item lists show their
  other value only once, below.
- The Band, Channel and Frequency rows tune live through ops->tune while being stepped; ESC tunes
  the old cell back. Changing Band keeps the channel number. LEFT/RIGHT step Frequency by 10 MHz
  while it is edited and do nothing in other edit rows.
- Reset picture sets the 14 PICTURE settings (Black level, Gamma and Highlights included; not the preset slot or the slots) back to their defaults (ops->setting for each one that
  changed), then sends UI_ACT_RESET_PICTURE.
- Back to HD: the first OK arms it, showing "PRESS OK AGAIN" in warning yellow and a help line. A
  second OK within 5 s sends UI_ACT_BACK_TO_HD. ESC, moving to another row or changing tab disarms
  it, and so does the 5 s timeout. REC does not disarm it.
- Signal details opens inside the row (OK toggles, ESC closes). It shows signal dB, locked or no
  lock with the time locked, each antenna's share of locked time (counted by the library from
  `st->antenna`), the antenna in use now, and lock drops since start (counted by the library; drops
  during search are not counted). The receiver needs no new fields for this.
- ESC in the menu goes back one step: out of the edit (restoring the value), out of the Back to HD
  question, closing Signal details, then back to the channel panel. ESC there returns to live view.
- Search: started from the panel button or the menu row; the frequency before the search is
  remembered.
  - ESC while the search runs sends SEARCH_CANCEL, tunes the old frequency, and goes to LIVE.
  - OK on a result tunes it and goes to LIVE. While the search still runs, it sends SEARCH_CANCEL
    first.
  - The selection follows the result's frequency when the receiver re-sorts the list.
  - If the search ends with at least one result that has a picture, the list stays up and the first
    such result is selected. If nothing has a picture, "NO PICTURE FOUND" shows for 3 s, then the
    old frequency is tuned and the UI returns to LIVE.
  - ESC after the end tunes the old frequency without sending SEARCH_CANCEL.
  - Results without a picture can also be picked.
- Settings file: the first write comes 2 s after the last change, checked in `ui_tick`. If the
  write fails, it is retried 2 s later. `ui_free` writes anything still pending. Unknown keys and
  invalid values in the file are ignored (defaults are kept). Fine tune and Gain store AUTO as -99
  (`UI_AUTO`). DVR quality stores 4, 6 or 8.
- Help lines are one plain sentence per row (in `ui.c`). Aspect has one per value. The help area holds two lines; `ui_test` checks that every help text (each row, each Aspect value, the Back to HD question, the display-mode failure message) wraps into at most two lines at surface heights 600, 720 and 1080. The menu width is fixed in design units, so only the font rounding differs between sizes.

## Not verified

- Nothing was run on the VRX: not the speed on Cortex-A55, not the look on the real overlay plane
  or HDMI output, not the plane's alpha handling. The output follows the DRM_FORMAT_ARGB8888
  premultiplied layout as described, but the plane's blend mode (premultiplied or coverage) is set
  by the receiver.
- The aarch64 build was exercised only under qemu-user: behaviour checks and byte-identical
  renders. Timings were measured on x86-64 only.
- The comparison with the design is by eye: my renders against headless-Edge screenshots of the
  design HTML, made with the template values filled in by a small script.
- Screen sizes other than 1280x720, 1920x1080 and 1024x600 were not rendered.
- How the receiver will actually report `searching`, `search_done`, the levels and `found`, and
  whether `st->khz` follows ops->tune at once, is assumed (see "How the receiver drives it").
- Themes: only two were tried, the default and the charcoal/yellow test theme, both with Chakra
  Petch. The only other face tried was Chakra Petch Bold used as the regular face. No
  differently-shaped font was looked at, and no theme with translucent text colours.
- Recordings and player: tested only against a fake recorder in `ui_test.c`. How the real
  recorder orders files, how fast `rec_info` is on the SD card, and whether `playing` and
  `play_paused` follow the commands at once were not tried. With thousands of files, opening the
  list costs one `rec_info` call per file, up to 2000.
- Display modes: tested only against a fake mode list. How the real display reports rates
  (millihz rounding), how long a mode set takes, and whether the box is readable after a switch
  to an unusual mode were not tried.
