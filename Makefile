# SPDX-License-Identifier: GPL-3.0-or-later
# AnalogAscention: build the reference application for the box (aarch64) and the host-side tools.
#   make                 the application (build/analogascention), statically linked
#   make tools           build/rxfile for this machine: replays a raw stream recording through the demodulator
#   make test            the menu library's own test (renders every screen, checks the key logic)
#   make colourtest      the colour decoder against synthetic colour bars
#   make rxbench         the weak-signal benchmark (replays with noise, 20 .. 0 dB C/N): prints its table
#   make dmaperf         the DMA stream's stage 1 cost per pass (build/dmaperf here, build/dmaperf-a64 for the box)
#   make snowtest        no lock on the box's real snow (recordings with the VTX off; skipped without the corpus)
#   make whooptest       a tester's whoops (no clamp, sync pre-shoot): lock, no fades, vertical, picture flag (skipped without them)
#   make acqbench        time to picture after each kind of event (cold start, retune, fade, VTX on, channel away and back)
#   make acqtest         the same against its regression limits (strong signal)
#   make BOARD=name      another board file from app/boards/
CROSS   ?= aarch64-linux-gnu-
CC      := $(CROSS)gcc
HOSTCC  ?= gcc
BOARD   ?= ascent_vrx_pro
VERSION := $(shell cat VERSION)
CFLAGS  ?= -O3 -ffast-math -mcpu=cortex-a55 -Wall
DEFS    := -DAA_VERSION=\"$(VERSION)\" -DAA_FAST

ENGINE  := engine/aa_engine.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/arlink.c engine/aa_latdbg.c engine/aa_rxlog.c engine/aa_fast.c
# The lean decoder (engine/aaf.c, chosen with AA_DECODER=fast) is built on its own: its reference arithmetic models
# the CPU's half-precision floats exactly and must not be compiled with -ffast-math.
AAF_OBJ := build/aaf.o
AAF_CFLAGS ?= -O3 -mcpu=cortex-a55 -Wall
ENGINE_INC := engine/frame_dma.inc engine/dma_wide.inc engine/dma_audio.inc engine/dma_tl.h engine/dma_tl4.h
UI      := ui/ui.c ui/ui_draw.c ui/osd.c ui/settings.c ui/chan.c ui/stbtt_impl.c
APP     := app/main.c app/drmout.c app/modepick.c app/edid.c app/vlock.c app/dvr.c app/audio.c app/fieldout.c app/usbvideo.c app/boards/$(BOARD).c

# Recording and playback use the box's hardware codec (Rockchip MPP). Give its headers and library to build them
# in (the application is then linked dynamically); without, the application is static and has no DVR. The 2D engine
# library (librga.so.2) is not linked: it is looked up when a recording starts (no headers needed; without it the
# CPU scales the pictures).
#   make MPP_INC=/path/to/mpp/inc MPP_LIB=/path/with/librockchip_mpp.so
ifneq ($(MPP_INC),)
DEFS    += -DAA_DVR -I$(MPP_INC)
LINK    := -L$(MPP_LIB) -l:librockchip_mpp.so.1 -ldl -Wl,--allow-shlib-undefined -Wl,-rpath-link,$(MPP_LIB)
else
LINK    := -static
endif

all: build/analogascention

build/analogascention: $(APP) $(ENGINE) $(AAF_OBJ) engine/aa_fast.h engine/aaf.h $(ENGINE_INC) $(UI) app/dvr.h app/audio.h app/usbvideo.h engine/aa_engine.h engine/ardsp.h engine/aa_latdbg.h engine/aa_rxlog.h ui/ui.h app/board.h app/drmout.h app/modepick.h app/edid.h app/vlock.h app/fieldout.h VERSION
	@mkdir -p build
	$(CC) $(CFLAGS) $(DEFS) -pthread -o $@ $(APP) $(ENGINE) $(AAF_OBJ) $(UI) $(LINK) -lm

$(AAF_OBJ): engine/aaf.c engine/aaf.h
	@mkdir -p build
	$(CC) $(AAF_CFLAGS) -c -o $@ engine/aaf.c

# the demodulator's source is kept in two files: engine/frame_v3.inc is spliced into engine/ardsp.c
splice:
	python3 engine/splice.py

tools: build/rxfile
build/rxfile: engine/rxfile.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/dma_tl.h engine/frame_dma.inc engine/dma_wide.inc engine/dma_audio.inc engine/ardsp.h engine/aa_latdbg.c engine/aa_latdbg.h
	@mkdir -p build
	$(HOSTCC) -O2 -w -o $@ engine/rxfile.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/aa_latdbg.c -lm

test:
	bash ui/build.sh build/ui-out

# the application's own tests on this machine: the mode choice (app/modepick.c) against screens' mode lists, the
# screens' EDIDs (app/edid.c; app/tests/edid_test.c: the parser on real EDIDs in app/tests/edid/, see SOURCES.txt there,
# and the choice of mode and Refresh Sync on each, for an NTSC and a PAL camera), the
# display lock (app/vlock.c) against a model of the display in each mode (pull-in, steady-state error, faults), the
# Field display modes (app/fieldout.c) on synthetic fields (how far a still edge, an OSD and a moving bar's comb move
# between pictures; build/fieldout_test REC.bin OUTDIR: a recording's planes for tools/field_jitter.py), and the
# engine started and stopped again and again (engine/tests/restart_test.c; REC=raw recording for real pictures), and the
# narrow filter's words to the radio, OFF after ALWAYS / AUTO included (engine/tests/narrow_test.c), fields without
# signal in every Without signal mode (engine/tests/nosignal_test.c: the engine watchdog ends a run with none for 5 s),
# the LO AFC against the receiver's notch in a model of the loop (engine/tests/afc_test.c), and USB video's picture
# conversion (app/tests/usbvideo_test.c: levels, geometry, mirror / flip)
apptest:
	@mkdir -p build
	$(HOSTCC) -O2 -Wall -Wextra -o build/modepick_test app/tests/modepick_test.c app/modepick.c app/edid.c -lm && build/modepick_test
	$(HOSTCC) -O2 -Wall -Wextra -o build/edid_test app/tests/edid_test.c app/edid.c app/modepick.c -lm && build/edid_test app/tests/edid
	$(HOSTCC) -O2 -Wall -Wextra -o build/vlock_sim app/tests/vlock_sim.c -lm && build/vlock_sim
	$(HOSTCC) -O2 -Wall -Wextra -o build/fieldout_test app/tests/fieldout_test.c app/fieldout.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/aa_latdbg.c -lm && build/fieldout_test
	$(HOSTCC) -O2 -Wall -Wextra -Iengine -pthread -o build/restart_test engine/tests/restart_test.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/aa_latdbg.c engine/aa_rxlog.c -lm && build/restart_test $(REC) 2>build/restart_test.log
	$(HOSTCC) -O2 -Wall -Wextra -pthread -o build/usbvideo_test app/tests/usbvideo_test.c app/usbvideo.c && build/usbvideo_test
	$(HOSTCC) -O2 -Wall -Wextra -Iengine -pthread -o build/narrow_test engine/tests/narrow_test.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/aa_latdbg.c engine/aa_rxlog.c -lm && build/narrow_test 2>build/narrow_test.log
	$(HOSTCC) -O2 -Wall -Wextra -Iengine -pthread -o build/nosignal_test engine/tests/nosignal_test.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/aa_latdbg.c -lm && build/nosignal_test 2>build/nosignal_test.log
	$(HOSTCC) -O2 -Wall -Wextra -Iengine -pthread -o build/afc_test engine/tests/afc_test.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/aa_latdbg.c engine/aa_rxlog.c -lm && build/afc_test

# the colour decoder against the standard: synthetic 75 % colour bars (NTSC with and without setup, PAL; the camera's
# subcarrier off by up to 300 Hz) through the tracker, measured against full-range BT.601 (engine/tests/colourbars.c)
# The fast decoder (engine/aaf.c) against a synthetic radio stream: lock, standard, levels, colour, geometry, the
# stream's stretches and antenna changes, weak and no signal, sound, how soon a row comes out (engine/tests/aaf_test.c).
fasttest:
	@mkdir -p build
	$(HOSTCC) -O2 -Wall -Wextra -Wno-unused-function -Iengine -o build/aaf_test engine/tests/aaf_test.c engine/aaf.c -lm && build/aaf_test

# The same built for the receiver's CPU: the NEON kernels must give the C reference's fields byte for byte. Runs
# under qemu's user emulation (QEMU=; four cases, about 8 minutes); on the receiver itself: build/aaf_test_a64.
QEMU ?= qemu-aarch64-static
fasttest-a64:
	@mkdir -p build
	$(CC) $(AAF_CFLAGS) -Wno-unused-function -static -Iengine -o build/aaf_test_a64 engine/tests/aaf_test.c engine/aaf.c -lm && $(QEMU) build/aaf_test_a64 -q

colourtest:
	@mkdir -p build
	$(HOSTCC) -O2 -Wall -o build/colourbars engine/tests/colourbars.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/aa_latdbg.c -lm && build/colourbars

# the reception log (engine/aa_rxlog.c) against 10 s of synthetic frames and fields; then tools/rxlog_stats.py reads it
rxlogtest:
	@mkdir -p build
	$(HOSTCC) -O2 -Wall -pthread -o build/rxlog_test engine/tests/rxlog_test.c engine/aa_rxlog.c -lm && build/rxlog_test build/rxlog_test.csv && python3 -I tools/rxlog_stats.py build/rxlog_test.csv

# the weak-signal benchmark: clean recordings under ../sessions (NTSC and PAL, the owner's camera and OSD) with noise
# added to the radio's I/Q, 20 .. 0 dB C/N; prints lines kept, fields locked, lock losses and relock time, luma PSNR,
# OSD glyph errors per step (tools/rxbench.py; options in RXBENCH, e.g. RXBENCH="--dev 0.63 --variant base
# --variant weak:RX_WEAK=1")
rxbench: build/rxbench
	python3 -I tools/rxbench.py $(RXBENCH)
build/rxbench: tools/rxbench.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/dma_tl.h engine/frame_dma.inc engine/dma_wide.inc engine/dma_audio.inc engine/ardsp.h engine/aa_latdbg.c engine/aa_latdbg.h
	@mkdir -p build
	$(HOSTCC) -O2 -Wall -Iengine -o $@ tools/rxbench.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/aa_latdbg.c -lm

# time to picture (tools/acqbench.py, build/rxbench event): per event ms to lock, first field, first right field, colour
# lock; options in ACQBENCH, e.g. ACQBENCH="--events drop:300:1500 --cn 999,8 --env ARDSP_FADE=0". AA_SESSIONS=DIR:
# the recordings' sessions folder when not ../sessions (a worktree)
acqbench: build/rxbench
	python3 -I tools/acqbench.py $(ACQBENCH)
acqtest: build/rxbench
	python3 -I tools/acqbench.py --check

# the DMA stream's stage 1 cost (tools/dmaperf.c): build/dmaperf for this machine, build/dmaperf-a64 for the box (static;
# both with the per-pass timers). Run: dmaperf REC.bin [repeat] [max_frames] on AADR recordings
dmaperf: build/dmaperf build/dmaperf-a64
build/dmaperf: tools/dmaperf.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/dma_tl.h engine/frame_dma.inc engine/dma_wide.inc engine/dma_audio.inc engine/ardsp.h engine/aa_latdbg.c engine/aa_latdbg.h
	@mkdir -p build
	$(HOSTCC) -O3 -ffast-math -Wall -Iengine -DARDSP_DMA_PROF -o $@ tools/dmaperf.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/aa_latdbg.c -lm
build/dmaperf-a64: tools/dmaperf.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/dma_tl.h engine/frame_dma.inc engine/dma_wide.inc engine/dma_audio.inc engine/ardsp.h engine/aa_latdbg.c engine/aa_latdbg.h
	@mkdir -p build
	$(CC) $(CFLAGS) -Iengine -DARDSP_DMA_PROF -static -o $@ tools/dmaperf.c engine/ardsp.c engine/dma_tl.c engine/dma_tl4.c engine/aa_latdbg.c -lm

# no lock on snow: raw recordings of the box with no transmitter on (VTX off), CPU path wide / narrow ALWAYS / AUTO and
# DMA path narrow / wide, through build/rxfile; the locked share of the stream per kind must stay at or under 2 %
# (engine/tests/snowlock.py; options in SNOWTEST, e.g. SNOWTEST="-v --env ARDSP_LOWSYNC=0"). The corpus (~5 GB) is not
# in the repository: AA_SNOW_CORPUS=DIR, by default /mnt/h/AscentAnalog-scratch/snowlock/corpus; without it the test is
# skipped (and says so)
snowtest: build/rxfile
	python3 -I engine/tests/snowlock.py $(SNOWTEST)

# a tester's whoops (transmitters without a clamp and with a pre-shoot before the sync edge, beta4 field report
# 2026-12-04): lock held, no fades, the vertical interval found, the picture flag within 200 ms (engine/tests/whoops.py).
# The two captures (16 MB each) are not in the repository: AA_TESTER_DIR=DIR, by default /mnt/h/AscentAnalog-scratch/tester1;
# without them the test is skipped (and says so)
whooptest: build/rxfile
	python3 -I engine/tests/whoops.py $(WHOOPTEST)

clean:
	rm -rf build

.PHONY: all splice tools test apptest colourtest fasttest fasttest-a64 rxlogtest rxbench acqbench acqtest snowtest whooptest dmaperf clean
