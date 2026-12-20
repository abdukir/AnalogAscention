# Releasing

How the repository is published for the first time, how a version is released, and what comes after it (the
Buildroot hash, the fpvOS pull request). Every command here is for the owner to run; nothing in the repository
runs them by itself (the release workflow is off until it is turned on, see 2.4).

## 1. First publication

The repository's home: https://github.com/abdukir/AnalogAscention, public. The first commit was made on 2026-11-27;
the first release, v0.1.0-beta1 (a pre-release), on 2026-11-28, with its assets built by hand (2.6).

1. **Identity.** Commits carry the author's name and e-mail. Set them for this repository only, so that the
   global identity of the PC does not end up in the history; GitHub's no-reply address (Settings > Emails) keeps
   the real e-mail out of it. Check `git config user.signingkey` and `commit.gpgsign` too: a signing key of another
   identity would be added to every commit.

   ```sh
   git config user.name "abdukir"
   git config user.email "<the no-reply address from GitHub's settings>"
   ```

2. **Line ends and executable bits.** `.gitattributes` makes git store LF for every text file. On this Windows
   checkout `core.filemode` is off, so git would record every file as not executable; the scripts are marked
   explicitly when staged:

   ```sh
   git add -A
   git add --chmod=+x firmware/build.sh ui/build.sh ui/check_asan.sh ui/font/gen_font.py \
       packaging/snapshot-to-png.sh packaging/fpvos/analogascention-ctl packaging/fpvos/S75analogascention \
       packaging/fpvos/install-addon.sh packaging/fpvos/desktest.sh packaging/fpvos/fpvos-pr.sh packaging/fpvos/boxtest.sh
   git status --short        # everything "A"; nothing under build/, ui/build/, ui/out/, no *.img, no *.json
   git ls-files --stage | grep ^100755     # the eleven scripts above (every file that starts with #!)
   ```

3. **One first commit.** Recommended: the tree as it is, in one commit. It is the version that was tested on the
   box and in CI; splitting it into engine / menu / application / packaging commits after the fact would make
   commits that never existed and that do not build on their own (the application needs the engine and the
   menu). The history of how it was made is in the research tree, which is not published.

   ```sh
   git commit -m "Initial import: analog 5.8 GHz receiver mode for AR8030 receivers (Caddx Ascent VRX Pro, fpvOS)"
   ```

4. **The repository on GitHub, private.** With the GitHub CLI (`gh auth login` first), or by hand on github.com
   (New repository, owner abdukir, name AnalogAscention, Private, no README / licence / .gitignore: they are in
   the commit), then `git remote add origin ...` and `git push -u origin main`:

   ```sh
   gh repo create abdukir/AnalogAscention --private --description "Analog 5.8 GHz FPV receiver mode for AR8030 digital receivers (Caddx Ascent VRX Pro, fpvOS)" --source . --remote origin --push
   ```

5. **Settings on GitHub.**
   - Actions: allowed (Settings > Actions > General); the `build` workflow runs on the first push. Private
     repositories spend the account's Actions minutes (a run of `build` takes a few minutes).
   - Security: Settings > Code security > Private vulnerability reporting: on (`.github/SECURITY.md` points to it;
     GitHub may offer it only once the repository is public).
   - Branch protection for `main` (Settings > Branches, or Rules): require a pull request and the `build` checks
     (`test`, `static`, `dvr`) to pass. On a private repository of a free account GitHub may not offer it; then it
     comes with the repository going public.
   - Do not set `AA_RELEASE_ENABLED` yet (2.4).

6. **The first CI run.** Under Actions > build, all three jobs green:
   - `test`: the menu library's test ends "N checks, 0 failed"; `desktest.sh` prints "ash: ... passed, 0 failed"
     and "dash: ... passed, 0 failed"; the step "No radio config or image tracked" passes.
   - `static` and `dvr`: `file build/analogascention` says ARM aarch64, statically linked / dynamically linked;
     the `dvr` job lists `NEEDED librockchip_mpp.so.1`. The two binaries are under the run's artifacts.

7. **Before the repository goes public:** screenshots in `docs/screenshots/` (README.md says how), README.md's
   status table read once more against what was tested since, `docs/THIRD_PARTY.md` read once more. A Buildroot
   build (fpvOS's included) can only download from a public repository: the fpvOS pull request waits for that.

## 2. A release

### 2.1 What a release carries, and why

| Asset | For | Why it is an asset |
|---|---|---|
| `analogascention-X.Y.Z.tar.gz` | the Buildroot package (fpvOS) | the source, made by `git archive` of the tag: the same bytes every time, unlike GitHub's own archive links, so its hash can be pinned |
| `analogascention.img` | the Buildroot package, `install-addon.sh` | the radio image is not in git, and a Buildroot build cannot make it without Open8030's own RISC-V toolchain; rebuilt from the tag in the workflow, it must match `firmware/analogascention.img.sha256` |
| `analogascention-dmawide.img` | the Buildroot package, the add-on bundle | the radio image's 16 MHz DMA-stream variant for the experimental SIGNAL > Sample path DMA (STREAM mode 43; it replaces `analogascention-dmastream.img`, beta4's, whose modes it has), made the same way from `firmware/open8030-analog-dmawide.patch`; must match `firmware/analogascention-dmawide.img.sha256` |
| `analogascention-X.Y.Z-fpvos-addon.tar.gz` | users with an fpvOS card | the five files `install-addon.sh` puts on the card, with the receiver built **with** recording and playback: every fpvOS VRX Pro image has `librockchip_mpp.so.1` |
| `analogascention-X.Y.Z-aarch64-dvr` | the same receiver on its own | for replacing just the binary while testing |
| `analogascention-X.Y.Z-aarch64-static` | any other aarch64 system, tests | runs without MPP (no recording and playback) and without the system's libraries |
| `SHA256SUMS` | everyone | |

The Buildroot package builds the receiver itself (against the system's MPP); it only needs the first three.

A pre-release also carries the **test image** (fpvOS with the package and the kestrel-gnd menu row, built by this
project, part A of `docs/INSTALL.md`), made by hand on the PC with fpvOS's own build:
`fpvOS-vrxpro-snapshot-<fpvOS commit>-analogascention-X.Y.Z.img.xz`, its `.sha256`, `SHA256SUMS-image`,
`INSTALL-image.txt`, `NOTICE-image.txt`, and the image's licences and corresponding source as Buildroot's
`legal-info` saves them (`...-licenses.tar.xz`, `...-sources.tar`).

### 2.2 Before the tag

1. Version: `VERSION`, `ANALOGASCENTION_VERSION` in `packaging/buildroot/analogascention/analogascention.mk`, and
   in `CHANGELOG.md` the section's heading (`## X.Y.Z (YYYY-MM-DD)`, from "unreleased").
2. The radio image: `firmware/build.sh` in a fresh work directory (`firmware/build.sh /tmp/o8030-release`) must end
   with "sha256 matches". If the patch changed on purpose, its new SHA-256 goes into
   `firmware/analogascention.img.sha256` and into the `analogascention.img` line of
   `packaging/buildroot/analogascention/analogascention.hash`. The same for the DMA-stream variant
   (`firmware/README.md`, "Build it"; `analogascention-dmawide.img`).
3. The tests: `make`, `make test`, `bash packaging/fpvos/desktest.sh ash` and `dash`, and the CI run of the
   commit green. What was tested on the box goes into `CHANGELOG.md` and the README's status table.
4. Commit: `git commit -am "Release X.Y.Z"`.

A release is prepared on a `release/X.Y.Z` branch made from `develop` (steps 1 to 4 happen there), and reaches
`main` through a pull request. `main` only ever moves by such a merge (or a `hotfix/` branch); see
`CONTRIBUTING.md`, "Branches and pull requests".

### 2.3 The tag

After the `release/X.Y.Z` pull request is merged into `main`:

```sh
git switch main && git pull --ff-only
git tag -a vX.Y.Z -m "AnalogAscention X.Y.Z"
git push origin vX.Y.Z
git switch develop && git merge --no-ff main && git push origin develop    # develop gets the release commit back
```

Betas are published as normal releases (not GitHub "pre-releases"), so that the newest one is the repository's
**Latest** release and `releases/latest` points at it.

### 2.4 The release workflow

`.github/workflows/release.yml` builds the assets from the tag and attaches them to a **draft** release, which
nobody sees until it is published. It is off until the repository variable `AA_RELEASE_ENABLED` is `true`
(Settings > Secrets and variables > Actions > Variables > New repository variable); a tag pushed before that
runs the workflow, which skips its job. To run it for a tag pushed while it was off: set the variable, then
delete and push the tag again (`git push origin :vX.Y.Z && git push origin vX.Y.Z`), or make the assets by hand
(2.6).

What it does: checks the tag against `VERSION`, rebuilds the radio image (`firmware/build.sh`, which fails on a
different SHA-256), builds the receiver static and with MPP (MPP built from the commit fpvOS pins), runs the tests,
makes the tarball with `git archive`, the add-on bundle and `SHA256SUMS`, and creates the draft with the
`CHANGELOG.md` section as its text.

### 2.5 Publishing the draft

On the release page: the seven assets; `analogascention.img`'s line in `SHA256SUMS` is the SHA-256 in
`firmware/analogascention.img.sha256` (and `analogascention-dmawide.img`'s the one in its `.sha256`); the add-on bundle holds `analogascention`, `analogascention-ctl`,
`S75analogascention`, `install-addon.sh`, `analogascention.img`. Then Publish.

### 2.6 By hand (the same as the workflow)

The first one, v0.1.0-beta1, was made this way, on the PC (WSL, Ubuntu 24.04, the same tools as the workflow's
runner), so that the assets could be checked before anything was uploaded, rather than trusting a workflow that
had never run. A version with a label (`0.1.0-beta1`) is a GitHub pre-release (`--prerelease`).

```sh
V=$(cat VERSION)
firmware/build.sh /tmp/o8030-release                       # radio image, checked
# the 16 MHz DMA-stream variant: firmware/README.md, "Build it" -> analogascention-dmawide.img, checked
make && cp build/analogascention analogascention-$V-aarch64-static && make clean
make MPP_INC=/path/to/mpp/inc MPP_LIB=/path/to/mpp/build/mpp && cp build/analogascention analogascention-$V-aarch64-dvr
git archive --format=tar --prefix=analogascention-$V/ v$V | gzip -n -9 > analogascention-$V.tar.gz
# the add-on bundle and SHA256SUMS: as in release.yml, step "Source tarball and the fpvOS add-on"
gh release create v$V --draft --title "AnalogAscention $V" --notes-file notes.md analogascention-$V.tar.gz \
    firmware/analogascention.img analogascention-dmawide.img analogascention-$V-aarch64-dvr analogascention-$V-aarch64-static \
    analogascention-$V-fpvos-addon.tar.gz SHA256SUMS
```

## 3. After the release

1. **The tarball's hash in the Buildroot package.** The tarball cannot carry its own hash, so it follows in the
   next commit: its line from `SHA256SUMS` into `packaging/buildroot/analogascention/analogascention.hash`
   (`sha256  <hash>  analogascention-X.Y.Z.tar.gz`), and the three lines from "Until the v..." to
   `BR_NO_CHECK_HASH_FOR` out of `analogascention.mk`. Check it in Buildroot (`make analogascention-dirclean
   analogascention-source` with the package, no `OVERRIDE_SRCDIR`): both downloads say `OK`. Commit:
   `git commit -am "Buildroot package: the X.Y.Z tarball's hash"`. (For 0.1.0-beta1 this was done before the push:
   the assets were built on the PC from the tagged commit, so the hash was known; the tag stays on the release commit.)
2. **fpvOS:** the package is fpvOS's own (`br-external/package/analogascention` and `analogascention-radio`,
   since gehee/fpvOS#19; it has diverged from `packaging/buildroot/`, see `packaging/fpvos/README.md`). A release
   there is a pull request to fpvOS's `next` with the version line in `analogascention.mk` and the tarball's line in
   `analogascention.hash`, nothing else while `firmware/build.sh` pins the same Open8030 commit. Check it with a
   Buildroot build of `analogascention` and `analogascention-radio`: every radio image the same as its
   `firmware/*.img.sha256`. (`fpvos-pr.sh` made the first pull request; it does not make this one.)
3. **kestrel-gnd:** fpvOS's own program carries a copy of `engine/` (`third_party/analogascention`, its `README.md`
   says which commit). A release with engine changes is a pull request to https://github.com/gehee/kestrel-gnd that
   copies the engine files of the tagged commit unchanged, then a pin move in fpvOS. The launcher row
   (`packaging/fpvos/kestrel-gnd-analog-receiver-row.patch`, gehee/kestrel-gnd#16) is no longer in kestrel-gnd's
   `next`; it is only built into this project's own test image.
