# Contributing

Thank you for looking. AnalogAscention is a small project, developed so far on one Caddx Ascent VRX Pro; reports
from other units and other boards are as welcome as code.

## Branches and pull requests

| Branch | What it holds |
|---|---|
| `main` | released code only. Every commit on `main` is a release and has a tag (`v0.1.0-beta10`). |
| `develop` | the next release. All new work is merged here first. |
| `feature/<name>`, `fix/<name>` | one change each, started from `develop`. |
| `release/<version>` | made from `develop` when a release is prepared (version, changelog, release tests), then merged into `main` and back into `develop`. |
| `hotfix/<name>` | an urgent fix for the current release, started from `main`, merged into `main` and `develop`. |

How a change gets in:

1. Fork the repository, or make a branch if you have write access: `git switch -c fix/short-name origin/develop`.
2. Make the change. Run `make test` and `make apptest` (below).
3. Open a pull request **against `develop`**. The template asks what changed and how it was tested. A pull
   request against `main` from any other branch fails the `pr-target` check; change its base branch to `develop`.
4. The `build` checks have to pass. One change per pull request keeps the review short.

Found a bug or tested a release? The [issue forms](https://github.com/abdukir/AnalogAscention/issues/new/choose)
ask for what is needed: your setup, camera and VTX, a diagnostic capture, the DVR recording.

## Building

On Linux or WSL (Ubuntu 24.04 is what it is developed on), with `gcc`, `make`, Python 3 and an aarch64 cross
compiler (`gcc-aarch64-linux-gnu`):

```sh
make                         # build/analogascention: aarch64, static, without recording and playback
make MPP_INC=<dir with rk_mpi.h> MPP_LIB=<dir with librockchip_mpp.so.1>
                             # with recording and playback (linked dynamically against the box's MPP)
make BOARD=<name>            # another board file from app/boards/
make tools                   # build/rxfile, the replay tool, for this machine
firmware/build.sh            # the radio image; prerequisites and what it downloads: firmware/README.md
```

The demodulator's per-frame code lives in `engine/frame_v3.inc` and is spliced into `engine/ardsp.c`: edit the
`.inc` file, then `make splice` (or `python3 -I engine/splice.py`), and commit both.

## Testing

What can be tested without a box:

| Command | What it checks |
|---|---|
| `make test` (`bash ui/build.sh build/ui-out`) | the menu library: key logic, settings file, every screen rendered at three sizes and compared pixel for pixel with `ui/test_ref_hashes.txt`; also compiles the library for aarch64 |
| `bash ui/check_asan.sh` | the same test under AddressSanitizer and UndefinedBehaviorSanitizer |
| `make apptest` | the application's display logic: the mode choice (`app/modepick.c`) against several screens' mode lists, the display lock (`app/vlock.c`, the code the receiver runs) against a model of the display at 720p / 1080p / 1080p120 / 1440p / PAL, with faults (writes ignored), next to the lock as it was before, and the Field display modes (`app/fieldout.c`) on synthetic fields (`build/fieldout_test REC.bin DIR` + `tools/field_jitter.py planes DIR` for a recording) |
| `bash packaging/fpvos/desktest.sh ash` (and `dash`) | the mode switch, the start-up script and the installer against a fake fpvOS (needs `busybox`) |
| `firmware/build.sh` | that the radio image still builds to the SHA-256 in `firmware/analogascention.img.sha256` |
| `make tools`, then `build/rxfile` | the demodulator, on a recording of the radio's stream (below) |

If you change the menu's default look on purpose, look at the PNGs in the output directory and then copy its
`render_hashes.txt` over `ui/test_ref_hashes.txt`.

### The replay tool

The receiver can record the raw sample stream as the radio sends it: start it with `AA_DEBUG_HOOKS=1` in its
environment (the test hooks below are off without it), and while it runs, write a number of USB frames into
`/tmp/analogascention-rec` (one frame holds six video lines, so 2600 frames, the default, are about one second or 60
fields of NTSC):

```sh
echo 2600 > /tmp/analogascention-rec   # on the box; the file appears as /tmp/analogascention-rec.bin when complete
```

Copy `/tmp/analogascention-rec.bin` to the PC and run the demodulator over it:

```sh
build/rxfile analogascention-rec.bin out/field 8 0     # writes 8 fields as line-doubled PGM files, prints statistics
RX_COLOR=1 build/rxfile analogascention-rec.bin out/field 8 0    # colour PPM instead
```

The arguments are the recording, an output prefix, how many fields to write (default 8) and how many to skip
first. Changes to the demodulator are easiest to judge this way: the same recording before and after.

### On a box

Changes to the receiver, the radio image or the scripts have to be tried on a box in the end. The other test
hooks (`/tmp/analogascention-cmd`, `-key`, `-snap`, all only with `AA_DEBUG_HOOKS=1`) are described in `app/main.c`,
`docs/ARCHITECTURE.md` and `docs/PORTING.md`. The receiver is quiet by default (start-up, lock acquired / lost,
settings, recordings, errors); `-v` (or `AA_VERBOSE=1`) adds a status line a second and the demodulator's debug
messages, and `analogascention -n -v` runs without a display. Say in a pull
request what you ran on which box and what you saw; a change that has only been desk-tested is fine too, if it
says so. `packaging/fpvos/README.md` lists the box tests the scripts still need.

## How the code is written

Read a few files first; the style is consistent:

- C11 (C in `engine/`, `ui/` and `app/`), four spaces, lines up to about 120 columns. No dependencies beyond libc,
  pthreads and libm, except MPP for recording, which is optional.
- Every file starts with its SPDX line (`GPL-3.0-or-later` for this project's own code) and a line or two on what
  it is.
- Comments say why, in plain words: what was measured, what went wrong without it, what a number is. Not what the
  next line does. When a value comes from a measurement, the comment says so and gives the figure.
- Real-time paths stay real-time: the picture thread never waits for the menu, the recorder or the disk; anything
  that redraws or writes runs at idle priority (`docs/ARCHITECTURE.md`). A change that might cost the picture
  should come with numbers: dropped blocks, `hlost`, CPU per field, before and after.
- Shell scripts that run on the box are for BusyBox ash: POSIX sh, no bash features. Quote variables, keep state in
  `/run`, and make every change undoable by the matching stop.
- Documentation is plain English, short sentences, no marketing. Say what was tested and how, and what was not.

## Licence

By contributing you agree that your contribution is licensed under GPL-3.0-or-later, like the rest of the project.
Code taken from elsewhere needs its origin and licence in `docs/THIRD_PARTY.md`.

## Reporting

Bugs, test reports and reports from other hardware: the issue forms on GitHub ask for what helps (your setup, a
diagnostic capture, recordings). Security problems: privately, `.github/SECURITY.md`. How a release is made: `docs/RELEASING.md`.
