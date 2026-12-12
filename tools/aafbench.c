// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// aafbench REC.bin [MAXFRAMES] [OUTPREFIX]: the lean decoder (engine/aaf.c) over an AADR recording of mode 59, from
// memory, one thread. Prints the time per frame (and per stage with AAF_PROF=1), the fields' checksum and the
// decoder's view of the signal; with OUTPREFIX writes each field as PREFIX_fNNN.fld (u32 rows, rows x 720 luma,
// rows x 720 chroma: the format of rxfile's RX_RAW, tools that read one read the other).
// AAF_REPEAT=n: the whole recording n times (timing); AAF_SKIP=n: fields not written; AAF_MAXW=n: fields written.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include "aaf.h"
static const char *prefix; static int written, maxw = 1 << 30, skipf; static uint32_t csum = 2166136261u; static uint64_t nfields; static int quiet;
static void on_field(void *u, const uint8_t *luma, const uint8_t *chroma, int lines, int pal, double line_us, int parity, uint64_t no) {
    (void)u; (void)pal; (void)line_us; (void)parity;
    if (quiet) return;
    nfields++;
    for (int i = 0; i < lines * AAF_COLS; i++) { csum = (csum ^ luma[i]) * 16777619u; }
    for (int i = 0; i < lines * AAF_COLS; i++) { csum = (csum ^ chroma[i]) * 16777619u; }
    if (!prefix || written >= maxw || (int)no <= skipf) return;
    char name[600]; snprintf(name, sizeof name, "%s_f%03llu.fld", prefix, (unsigned long long)no);
    FILE *f = fopen(name, "wb"); if (!f) return;
    const uint32_t nr = (uint32_t)lines; fwrite(&nr, 4, 1, f);
    fwrite(luma, 1, (size_t)lines * AAF_COLS, f); fwrite(chroma, 1, (size_t)lines * AAF_COLS, f); fclose(f); written++;
}
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: aafbench REC.bin [MAXFRAMES] [OUTPREFIX]\n"); return 2; }
    const int maxf = argc > 2 ? atoi(argv[2]) : 1 << 30; prefix = argc > 3 ? argv[3] : NULL;
    const int rep = getenv("AAF_REPEAT") ? atoi(getenv("AAF_REPEAT")) : 1, prof = getenv("AAF_PROF") ? atoi(getenv("AAF_PROF")) : 0;
    if (getenv("AAF_SKIP")) skipf = atoi(getenv("AAF_SKIP"));
    if (getenv("AAF_MAXW")) maxw = atoi(getenv("AAF_MAXW"));
    FILE *f = fopen(argv[1], "rb"); if (!f) { perror(argv[1]); return 1; }
    fseek(f, 0, SEEK_END); const long sz = ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t *buf = malloc((size_t)sz); if (!buf || fread(buf, 1, (size_t)sz, f) != (size_t)sz) { fprintf(stderr, "read failed\n"); return 1; }
    fclose(f);
    // the frames' places
    size_t *off = malloc(sizeof(size_t) * 1000000); uint32_t *ln = malloc(sizeof(uint32_t) * 1000000); int nf = 0;
    for (size_t o = 0; o + 16 <= (size_t)sz && nf < maxf && nf < 1000000;) {
        uint32_t magic, l; memcpy(&magic, buf + o, 4); memcpy(&l, buf + o + 4, 4);
        if (magic != 0x52444141u || o + 16 + l > (size_t)sz) break;
        off[nf] = o + 16; ln[nf] = l; nf++; o += 16 + l;
    }
    double best = 1e9; aaf_stats_t st; memset(&st, 0, sizeof st); int bad = 0;
    double lt = 0, lper = 0, hpos = 0, hage = 0; int lfl = 0, lpal = 0, hval = 0, hpal = 0, ltn = 0, hn = 0; float hfl = 0;
    for (int r = 0; r < rep; r++) {
        aaf_t *d = aaf_new(on_field, NULL); aaf_set_prof(d, prof);
        if (getenv("AAF_REF")) aaf_set_ref(d, atoi(getenv("AAF_REF")));
        if (getenv("AAF_COLOUR")) aaf_set_colour(d, atoi(getenv("AAF_COLOUR")));
        { int g[4]; const int k = getenv("AAF_CGATE") ? sscanf(getenv("AAF_CGATE"), "%d,%d,%d,%d", &g[0], &g[1], &g[2], &g[3]) : 0; if (k == 4) aaf_set_colour_gates(d, g[0], g[1], g[2], g[3]); else if (k >= 2) aaf_set_colour_gate(d, g[0], g[1]); }   // (the colour gate, the engine's hundredths)
        if (getenv("AAF_SHARP")) aaf_set_sharpness(d, atoi(getenv("AAF_SHARP")));
        if (getenv("AAF_HALF")) aaf_set_half(d, atoi(getenv("AAF_HALF")));
        if (getenv("AAF_CSMOOTH")) aaf_set_csmooth(d, atoi(getenv("AAF_CSMOOTH")));
        if (getenv("AAF_IQ")) aaf_set_iqbal(d, atoi(getenv("AAF_IQ")));
        quiet = r > 0; bad = 0;
        const double t0 = now();
        for (int i = 0; i < nf; i++) if (aaf_frame(d, buf + off[i], ln[i])) bad++;
        const double t = now() - t0; if (t < best) best = t;
        aaf_stats(d, &st); ltn = aaf_line_timing(d, &lt, &lper, &lfl, &lpal); hn = aaf_hole(d, &hfl, &hval, &hpal, &hpos); hage = (aaf_head(d) - hpos) * 0.06; aaf_free(d);
    }
    printf("aaf: %d frames (%d not taken), %.2f us/frame (best of %d), %.1f x real time (a frame is 271.8 us of signal)\n", nf, bad, best / nf * 1e6, rep, 271.8e-6 * nf / best);
    printf("fields %llu checksum %08x | lines %llu, lock losses %llu, locked %d vlock %d %s line %.4f us\n", (unsigned long long)nfields, csum, (unsigned long long)st.lines, (unsigned long long)st.lock_losses, st.locked, st.vlock, st.pal ? "PAL" : "NTSC", st.line_us);
    printf("line timing: count %d, last line at %.1f cycles of the radio's clock, %.3f cycles a line, field line %d; holes %d (last at field line %.2f, valid %d, %.0f us before the end)\n", ltn, lt, lper, lfl, hn, hfl, hval, hage);
    printf("levels: sync %.2f blank %.2f MHz, tip noise %.3f MHz rms, video SNR %.1f dB; colour %d, sc %+.1f Hz, burst gain %.2f noise %.3f, cell noise %.2f\n", st.sync_mhz, st.blank_mhz, st.tip_noise_mhz, st.snr_db, st.colour_locked, st.sc_hz, st.burst_gain, st.burst_noise, st.chroma_noise);
    printf("timeline: units %llu, searched %llu, acquired %llu, drift steps %llu, slips %llu, no stamp %llu, seq gaps %llu, carried %llu, starts moved back %llu | amplitude A %.1f B %.1f, units on B %llu\n", (unsigned long long)st.units, (unsigned long long)st.tl_dp, (unsigned long long)st.tl_acq,
           (unsigned long long)st.tl_drift, (unsigned long long)st.tl_slip, (unsigned long long)st.tl_nostamp, (unsigned long long)st.seq_gaps, (unsigned long long)st.tl_head, (unsigned long long)st.tl_back, st.amp_a, st.amp_b, (unsigned long long)st.units_b);
    printf("envelope: C/N A %.1f B %.1f dB (in use %.1f), size A %.1f B %.1f, at a rail %.2f %%; sync edges found %llu of %llu lines, levels ok %d; fields without a picture %llu, restarts %llu\n", st.cn_db_a, st.cn_db_b, st.cn_db, st.env_a, st.env_b, st.clip_pct,
           (unsigned long long)st.hsyncs, (unsigned long long)st.lines, st.lev_ok, (unsigned long long)st.nosig_fields, (unsigned long long)st.restarts);
    printf("I/Q balance: A a %+.4f b %+.4f (measured ratio %.4f corr %+.4f), B a %+.4f b %+.4f (ratio %.4f corr %+.4f)\n", st.iq_a[0], st.iq_b[0], st.iq_ratio[0], st.iq_corr[0], st.iq_a[1], st.iq_b[1], st.iq_ratio[1], st.iq_corr[1]);
    if (prof) { const double k = 1e-3 / nf; printf("stages, us/frame: phase %.2f timeline %.2f demod %.2f tracker %.2f (luma %.2f chroma %.2f)\n", st.ns_ang * k, st.ns_tl * k, st.ns_dem * k, st.ns_trk * k, st.ns_luma * k, st.ns_chroma * k); }
    return 0;
}
