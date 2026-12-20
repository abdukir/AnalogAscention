# Adding AnalogAscention to another system

There are two ways, and they can be mixed.

## 1. Launcher: ship the reference application

The host system keeps its own program and menu and only gains one action: "start the analog receiver".

- Build and install: `packaging/buildroot/analogascention/` is a Buildroot package (copy the directory into the
  system's package tree or reference it from a `BR2_EXTERNAL`; the exact lines, and how the source and the radio
  image are fetched, are in `packaging/fpvos/README.md`). It installs `/usr/bin/analogascention`,
  `/usr/sbin/analogascention-ctl`, `/etc/init.d/S75analogascention` and the radio image (the radio config is made
  on the box from the box's own HD config). It has been built in Buildroot 2025.11.3 with and without Rockchip
  MPP, but not yet as part of a complete fpvOS image.
- The action: run `analogascention-ctl start`, detached (`setsid ... &`): the script stops the host's own video
  program, so the program that runs it must not wait for it. It loads the analog radio image (RAM only), raises the
  CPU governor, moves the radio's USB interrupts and the card, 2D engine and codec interrupts off core 0, and
  supervises the receiver. `analogascention-ctl stop` undoes all of it and starts the host's program again; the
  receiver's menu calls it for "Back to HD". For fpvOS's own menu there is a commit for kestrel-gnd that adds the
  row (`packaging/fpvos/kestrel-gnd-analog-receiver-row.patch`). It was merged upstream (gehee/kestrel-gnd#16) and
  later replaced there by the embedded way below: fpvOS's `next` now runs the engine inside kestrel-gnd
  (gehee/kestrel-gnd#21), and this project's own SD card image is the place where the launcher is still used.
- Start-up mode: `S75analogascention` brings the box back into analog mode at boot when the receiver's Start-up
  setting is REMEMBER and analog was the mode in use when it went off.
- The scripts in `packaging/fpvos/` are written for fpvOS (its init scripts `S12splash`, `S60ar8030`, `S70kestrel`
  and its radio bring-up `bb_only.sh`); another system needs its own version of those few lines.
- The radio image: `firmware/build.sh` builds it from Open8030 at the pinned commit plus one patch. A system that
  already builds Open8030 can apply `firmware/open8030-analog.patch` in its own build instead (the patch is against
  commit 61f4dc7; newer Open8030 needs a rebase).

The menu of the reference application does not have to look like the host's: its colours, fonts and the product
name are a theme (`ui/ui.h`, `ui_theme_t`), set by the application at start.

## 2. Embed: link the engine into your own program

`engine/aa_engine.h` is the whole interface:

```c
aa_config_t cfg; aa_config_default(&cfg);
aa_sink_t sink = { my_field, NULL, my_context };      // called with each finished field
if (aa_start(&cfg, &sink) == 0) {
    aa_tune(5740000);
    ...
    aa_status_t st; aa_get_status(&st);               // locked, signal quality, antenna
    aa_search_start(list_khz, n); ... aa_search_get(&s);
    aa_stop();
}
```

- A field arrives as 8-bit luma rows of 720 pixels plus a chroma plane (`aa_field_chroma()`), ready to be copied
  into an NV12 buffer; see `on_field()` in `app/main.c` for the 20 lines that do it.
- The engine starts its own threads and pins them: tracking thread on core 0 (real-time), demodulator workers on
  cores 1 to 3, the USB reader on core 3. The host program must leave those cores mostly free: the workers use about
  85 to 90 % each. Anything of the host's that redraws should run at idle priority (the reference menu does).
- The radio must already run the analog image and be reachable through the `arlink` character device, as fpvOS sets
  it up.
- `ui/` can be used with it or left out.

## What is specific to a board

See `docs/PORTING.md`. In short: the key ladder and file locations (`app/boards/*.c`), the display path
(`app/drmout.c` assumes Rockchip VOP2 planes), how the radio is powered up and loaded (the host system's scripts),
and a handful of calibration constants in the demodulator that were measured on one VRX Pro.
