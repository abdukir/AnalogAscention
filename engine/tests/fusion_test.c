// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
/* The pair stream's host side (engine/aa_fusion.c) against a simulated radio (make fusiontest):
 * - the radio requests of a run: the order and the words of start (STREAM 0, the radio's rate word and taps read
 *   once, HCLK raise / policy, the taps and the rate word written and read back, STREAM 61), renew, the dead man
 *   seen through renew, a restart (the radio's own words not read again), stop (everything as the radio had it), and
 *   every refusal undone (clock not stock, a read-back that differs, an image without mode 61 or HCLK, words left
 *   over from an earlier run); the AA_FUSION_* options;
 * - 'AAP1' frames: the parser on good, error, short and wrong frames, the counters (gaps, restarts, kinds, levels)
 *   and the hook. (The radio's own frames are parsed in firmware/dmafuse/fuse_test.c, make fusetest.) */
#define AA_FUSION 1
#include "aa_fusion.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

/* ---- the simulated radio ---- */
static struct {
    uint32_t hck, mode, rate, taps[33], armed, policy, opt, b9, c9;
    int has61, hashclk, raise_status, poke_bad_at, stream61_status;   /* failure injection */
    char log[64][32]; int nlog; int pokes;
} R;
static uint32_t rd32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
static void wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static void logs(const char *s) { if (R.nlog < 64) snprintf(R.log[R.nlog++], 32, "%s", s); }
static int sim_req(void *u, uint32_t id, const void *in_, uint32_t inlen, void *out_, uint32_t cap, uint32_t *got)
{
    (void)u; const uint8_t *in = in_; uint8_t *out = out_; char b[32]; *got = 0;
    if (id == AA_FUSION_REQ_STREAM) {
        const uint32_t m = rd32(in), n = rd32(in + 8);
        snprintf(b, sizeof b, "STREAM %u", m); logs(b);
        if (inlen != 12) return -22;
        if (m != 61 && R.hck == 0x94001101u && R.hashclk) { R.hck = 0x12001101u; R.armed = 0; }   /* (another mode: our raised clock lowered) */
        if (m == 61) { if (!R.has61) return -22; if (R.stream61_status) return R.stream61_status; if (n != AA_FUSION_N) return -22; }
        if (R.mode == 61 && m != 61) { R.hck = 0x12001101u; R.armed = 0; }
        R.mode = m; return 0;
    }
    if (id == AA_FUSION_REQ_PEEK) {
        const uint32_t a = rd32(in), n = rd32(in + 4);
        snprintf(b, sizeof b, "PEEK %03x %u", a - 0x0a110000u, n); logs(b);
        if (4 * n > cap) return -22;
        for (uint32_t i = 0; i < n; i++) { const uint32_t o = a - 0x0a110000u + 4 * i; wr32(out + 4 * i, o == 0x20c ? R.rate : o >= 0x210 && o <= 0x290 ? R.taps[(o - 0x210) / 4] : 0xdeadbeefu); }
        *got = 4 * n; return 0;
    }
    if (id == AA_FUSION_REQ_POKE) {
        const uint32_t n = rd32(in), fl = rd32(in + 4);
        snprintf(b, sizeof b, "POKE %03x %u", rd32(in + 8), n); logs(b);
        if (fl != 1 || inlen != 8 + 12 * n || n > 16) return -22;
        for (uint32_t i = 0; i < n; i++) {
            const uint32_t o = rd32(in + 8 + 12 * i), v = rd32(in + 12 + 12 * i);
            uint32_t back = v;
            if (++R.pokes == R.poke_bad_at) back = v ^ 1u;   /* (a word that does not stick) */
            if (o == 0x20c) R.rate = back; else if (o >= 0x210 && o <= 0x290) R.taps[(o - 0x210) / 4] = back; else return -22;
            wr32(out + 4 * i, back);
        }
        *got = 4 * n; return 0;
    }
    if (id == AA_FUSION_REQ_HCLK) {
        const uint32_t op = rd32(in + 4), a = rd32(in + 8);
        snprintf(b, sizeof b, "HCLK %u %u", op, op == 9 || op == 10 ? a : op == 1 ? rd32(in + 12) : 0); logs(b);
        if (!R.hashclk) return -2;
        int st = 0;
        if (op == 1) { st = R.raise_status ? R.raise_status : R.mode ? -16 : R.hck != 0x12001101u ? -1 : 0; if (!st) { R.hck = 0x94001101u; R.armed = 1; } }
        else if (op == 2) st = R.armed ? 0 : -1;
        else if (op == 3) { R.hck = 0x12001101u; R.armed = 0; if (R.mode == 61) R.mode = 0; }
        else if (op == 9) { R.policy = a; R.b9 = rd32(in + 12); R.c9 = rd32(in + 16); }
        else if (op == 10) st = R.mode == 61 ? -16 : !aa_fusion_opt_ok((int)a) || (rd32(in + 12) & 0xffu) > 3u || (rd32(in + 12) >> 8) > 16u ? -22 : (R.opt = a, 0);
        memset(out, 0, 64); wr32(out, R.hck); *got = 64; return st;
    }
    return -2;
}
static void radio_reset(void)
{
    memset(&R, 0, sizeof R);
    R.hck = 0x12001101u; R.rate = AA_FUSION_RATE_STOCK; memcpy(R.taps, aa_fusion_taps_stock, sizeof R.taps); R.has61 = 1; R.hashclk = 1;
}
static int stock(void) { return R.hck == 0x12001101u && R.rate == AA_FUSION_RATE_STOCK && !memcmp(R.taps, aa_fusion_taps_stock, sizeof R.taps) && R.mode != 61 && !R.armed; }
static int logis(const char *const *want, int n)
{
    if (R.nlog != n) return 0;
    for (int i = 0; i < n; i++) if (strcmp(R.log[i], want[i])) return 0;
    return 1;
}
static void logdump(void) { for (int i = 0; i < R.nlog; i++) printf("    %s\n", R.log[i]); }

/* ---- frames ---- */
static uint8_t fb[78 + 4 * 2016];
static size_t mkframe(uint32_t seq, uint32_t unit, uint32_t k, uint8_t flags, uint8_t sources, uint16_t la, uint16_t lb)
{
    memset(fb, 0, sizeof fb); memcpy(fb, "AAP1", 4);
    wr32(fb + 4, seq); wr32(fb + 8, k); wr32(fb + 12, unit); wr32(fb + 20, 123456u); fb[24] = 61; fb[25] = flags; fb[26] = 1; fb[27] = 16;
    wr32(fb + 28, 40u * 256u + 70u); wr32(fb + 32, flags & 4 ? 85u : 80000u); wr32(fb + 36, AA_FUSION_RATE); fb[40] = 0x34; fb[41] = 0x12; wr32(fb + 44, 0x00011234u);
    fb[56] = (uint8_t)la; fb[57] = (uint8_t)(la >> 8); fb[58] = (uint8_t)lb; fb[59] = (uint8_t)(lb >> 8); fb[76] = sources; fb[77] = 255;
    for (uint32_t i = 0; i < k; i++) wr32(fb + 78 + 4 * i, 0x01020304u + i);
    return 78 + 4 * (size_t)k;
}
static int hook_n; static uint32_t hook_seq; static const uint8_t *hook_p;
static void hook(void *u, const uint8_t *p, size_t len, const aa_fusion_frame_t *f, int64_t t_rd) { (void)len; (void)t_rd; hook_n += u == (void *)&hook_n; hook_seq = f->seq; hook_p = p; }

int main(void)
{
    aa_fusion_ctl_t c;
    /* ---- a run: start, renew, restart, stop ---- */
    radio_reset();
    unsetenv("AA_FUSION_HCLK"); unsetenv("AA_FUSION_POLICY"); unsetenv("AA_FUSION_RATE"); unsetenv("AA_FUSION_TAPS");
    aa_fusion_ctl_init(&c, sim_req, NULL);
    CHECK(c.hclk && !c.rate && !c.taps && c.dead_ms == 3000 && c.policy == 0, "defaults (the receiver's own rate word and taps)");
    setenv("AA_FUSION_RATE", "1", 1); setenv("AA_FUSION_TAPS", "1", 1);   // (the run below with both: their writes and their undoing)
    aa_fusion_ctl_init(&c, sim_req, NULL);
    CHECK(c.hclk && c.rate && c.taps, "AA_FUSION_RATE=1 AA_FUSION_TAPS=1");
    int r = aa_fusion_radio_start(&c);
    {
        const char *const w[] = {"STREAM 0", "PEEK 20c 1", "PEEK 210 33", "HCLK 1 3000", "HCLK 9 0", "HCLK 10 0", "POKE 210 16", "POKE 250 16", "POKE 290 1", "POKE 20c 1", "STREAM 61"};
        CHECK(r == 0 && logis(w, 11), "start: %d", r); if (!logis(w, 11)) logdump();
    }
    CHECK(R.mode == 61 && R.hck == 0x94001101u && R.rate == AA_FUSION_RATE && !memcmp(R.taps, aa_fusion_w20a, sizeof R.taps) && c.streaming && c.raised, "running state");
    R.nlog = 0; CHECK(aa_fusion_radio_renew(&c) == 0 && R.nlog == 1 && !strcmp(R.log[0], "HCLK 2 0"), "renew");
    /* the radio's dead man (or a stop): renew says so */
    R.armed = 0; R.hck = 0x12001101u; R.mode = 61;
    CHECK(aa_fusion_radio_renew(&c) == -1 && !c.raised, "renew after the radio lowered the clock");
    CHECK(aa_fusion_radio_renew(&c) == 0, "renew while not raised: nothing");
    /* a restart: the radio's own words are not read again (the radio holds ours now) */
    R.nlog = 0; r = aa_fusion_radio_start(&c);
    {
        const char *const w[] = {"STREAM 0", "HCLK 1 3000", "HCLK 9 0", "HCLK 10 0", "POKE 210 16", "POKE 250 16", "POKE 290 1", "POKE 20c 1", "STREAM 61"};
        CHECK(r == 0 && logis(w, 9) && c.rate_old == AA_FUSION_RATE_STOCK, "restart: %d", r); if (!logis(w, 9)) logdump();
    }
    CHECK(aa_fusion_radio_policy(&c, 1) == 0 && R.policy == 1, "policy while streaming");
    R.nlog = 0; aa_fusion_radio_stop(&c);
    {
        const char *const w[] = {"STREAM 0", "HCLK 3 0", "POKE 20c 1", "POKE 210 16", "POKE 250 16", "POKE 290 1"};
        CHECK(logis(w, 6) && stock() && !c.streaming && !c.raised && !c.rate_set && !c.taps_set, "stop"); if (!logis(w, 6)) logdump();
    }
    aa_fusion_radio_stop(&c); CHECK(stock(), "stop twice");
    /* ---- refusals: all undone ---- */
    radio_reset(); R.hck = 0x92001101u; aa_fusion_ctl_init(&c, sim_req, NULL);
    r = aa_fusion_radio_start(&c);
    CHECK(r == -1 && !strcmp(c.last_step, "HCLK raise 300") && R.rate == AA_FUSION_RATE_STOCK && !memcmp(R.taps, aa_fusion_taps_stock, sizeof R.taps) && R.mode == 0, "clock not stock: refused, nothing written (%d, %s)", r, c.last_step);
    radio_reset(); R.poke_bad_at = 20; aa_fusion_ctl_init(&c, sim_req, NULL);
    r = aa_fusion_radio_start(&c);
    CHECK(r == -5 && !strcmp(c.last_step, "POKE taps w20a") && stock(), "a tap that does not stick: undone (%d, %s)", r, c.last_step);
    radio_reset(); R.poke_bad_at = 34; aa_fusion_ctl_init(&c, sim_req, NULL);
    r = aa_fusion_radio_start(&c);
    CHECK(r == -5 && !strcmp(c.last_step, "POKE 0x20c") && stock(), "a rate word that does not stick: undone (%d, %s)", r, c.last_step);
    radio_reset(); R.has61 = 0; aa_fusion_ctl_init(&c, sim_req, NULL);
    r = aa_fusion_radio_start(&c);
    CHECK(r == -22 && !strcmp(c.last_step, "STREAM 61") && stock(), "an image without mode 61: undone (%d, %s)", r, c.last_step);
    radio_reset(); R.hashclk = 0; R.has61 = 0; aa_fusion_ctl_init(&c, sim_req, NULL);
    r = aa_fusion_radio_start(&c);
    CHECK(r != 0 && !strcmp(c.last_step, "HCLK raise 300") && stock(), "an image without HCLK (dmadiv): refused (%d, %s)", r, c.last_step);
    /* words left over from a run that did not end: the stock ones written back */
    radio_reset(); R.rate = AA_FUSION_RATE; memcpy(R.taps, aa_fusion_w20a, sizeof R.taps); aa_fusion_ctl_init(&c, sim_req, NULL);
    CHECK(aa_fusion_radio_start(&c) == 0, "start over left-over words");
    aa_fusion_radio_stop(&c); CHECK(stock(), "left-over words: the stock ones back");
    /* ---- options ---- */
    radio_reset(); setenv("AA_FUSION_HCLK", "0", 1); setenv("AA_FUSION_POLICY", "auto", 1); setenv("AA_FUSION_HY", "300", 1); setenv("AA_FUSION_DEADMAN_MS", "10", 1);
    aa_fusion_ctl_init(&c, sim_req, NULL);
    CHECK(!c.hclk && c.policy == 1 && c.hy == 300 && c.dead_ms == 1000, "options");
    r = aa_fusion_radio_start(&c);
    CHECK(r == 0 && R.hck == 0x12001101u && R.mode == 61 && R.policy == 1, "AA_FUSION_HCLK=0: mode 61 at the stock clock");
    aa_fusion_radio_stop(&c); CHECK(stock(), "stop (stock clock)");
    setenv("AA_FUSION_POLICY", "b", 1); setenv("AA_FUSION_RATE", "0", 1); setenv("AA_FUSION_TAPS", "0", 1); unsetenv("AA_FUSION_HCLK"); unsetenv("AA_FUSION_DEADMAN_MS");
    radio_reset(); aa_fusion_ctl_init(&c, sim_req, NULL);
    R.nlog = 0; r = aa_fusion_radio_start(&c);
    {
        const char *const w[] = {"STREAM 0", "HCLK 1 3000", "HCLK 9 3", "HCLK 10 0", "STREAM 61"};
        CHECK(r == 0 && c.policy == 3 && logis(w, 5), "rate and taps off: neither read nor written"); if (!logis(w, 5)) logdump();
    }
    aa_fusion_radio_stop(&c); CHECK(stock(), "stop (no rate / taps)");
    unsetenv("AA_FUSION_POLICY"); unsetenv("AA_FUSION_RATE"); unsetenv("AA_FUSION_TAPS"); unsetenv("AA_FUSION_HY"); unsetenv("AA_FUSION_DEADMAN_MS");
    /* AA_FUSION_OPT: the quiet bits as the radio takes them (0x20 / 0x40 / 0x80 one at most, only with 1) */
    CHECK(aa_fusion_opt_ok(1) && aa_fusion_opt_ok(0x21) && aa_fusion_opt_ok(0x41) && aa_fusion_opt_ok(0x81) && aa_fusion_opt_ok(0x0300) && aa_fusion_opt_ok(0xff1e) && aa_fusion_opt_ok(0xff1f) &&
          aa_fusion_opt_ok(0x4501) && aa_fusion_opt_ok(0x8021) && aa_fusion_opt_ok(0x8000) && aa_fusion_opt_ok(0xc001) && !aa_fusion_opt_ok(0x40) && !aa_fusion_opt_ok(0x61) && !aa_fusion_opt_ok(0xc1) && !aa_fusion_opt_ok(0x10001) && !aa_fusion_opt_ok(-1), "AA_FUSION_OPT rule");
    setenv("AA_FUSION_OPT", "65", 1); radio_reset(); aa_fusion_ctl_init(&c, sim_req, NULL);
    r = aa_fusion_radio_start(&c);
    CHECK(c.opt == 0x41 && r == 0 && R.opt == 0x41u, "AA_FUSION_OPT=65 (0x41) sent (%d, opt %x)", r, R.opt);
    aa_fusion_radio_stop(&c);
    setenv("AA_FUSION_OPT", "64", 1); aa_fusion_ctl_init(&c, sim_req, NULL); CHECK(c.opt == 0, "AA_FUSION_OPT=64 (0x40, no 1): 0");
    setenv("AA_FUSION_OPT", "1", 1); setenv("AA_FUSION_LOOP", "4", 1); radio_reset(); aa_fusion_ctl_init(&c, sim_req, NULL);
    R.nlog = 0; r = aa_fusion_radio_start(&c);
    CHECK(c.mloop == 4 && r == 0 && R.opt == 1u, "AA_FUSION_LOOP=4 sent (%d)", r);
    aa_fusion_radio_stop(&c); unsetenv("AA_FUSION_LOOP");
    unsetenv("AA_FUSION_OPT");
    /* sel (policy 4): parsed, sent with its hys / dwell / running mean; quiet units unless AA_FUSION_OPT says otherwise */
    setenv("AA_FUSION_POLICY", "sel", 1); setenv("AA_FUSION_SEL_HYS", "20", 1); setenv("AA_FUSION_SEL_DWELL", "3", 1); setenv("AA_FUSION_AVG", "0", 1);
    radio_reset(); aa_fusion_ctl_init(&c, sim_req, NULL);
    CHECK(c.policy == 4 && c.sel_hys == 20 && c.sel_dwell == 3 && c.avg == 1 && c.opt == 1, "AA_FUSION_POLICY=sel (policy %d hys %u dwell %u avg %u opt %d)", c.policy, c.sel_hys, c.sel_dwell, c.avg, c.opt);
    r = aa_fusion_radio_start(&c);
    CHECK(r == 0 && R.policy == 4 && R.b9 == 20 && R.c9 == (3u | 1u << 16) && R.opt == 1u, "sel sent: op 9 4 / 20 / 3 | 1 << 16, op 10 1 (%u %u %x %u)", R.policy, R.b9, R.c9, R.opt);
    CHECK(aa_fusion_radio_policy(&c, 2) == 0 && R.policy == 2 && R.b9 == 0 && R.c9 == 1u << 16 && aa_fusion_radio_policy(&c, 4) == 0 && R.policy == 4 && R.b9 == 20, "policy while streaming: 2, then 4 again");
    aa_fusion_radio_stop(&c);
    setenv("AA_FUSION_OPT", "0", 1); aa_fusion_ctl_init(&c, sim_req, NULL); CHECK(c.opt == 0, "sel with AA_FUSION_OPT=0: chained");
    unsetenv("AA_FUSION_OPT"); unsetenv("AA_FUSION_SEL_HYS"); unsetenv("AA_FUSION_SEL_DWELL"); unsetenv("AA_FUSION_AVG");
    setenv("AA_FUSION_POLICY", "auto", 1); aa_fusion_ctl_init(&c, sim_req, NULL); CHECK(c.policy == 1 && c.opt == 1 && c.avg == 0, "auto: quiet units");
    setenv("AA_FUSION_POLICY", "7", 1); aa_fusion_ctl_init(&c, sim_req, NULL); CHECK(c.policy == 0 && c.opt == 0, "a policy out of range: dual, chained");
    unsetenv("AA_FUSION_POLICY"); aa_fusion_ctl_init(&c, sim_req, NULL); CHECK(c.policy == 0 && c.opt == 0, "defaults again: dual, chained");
    radio_reset(); aa_fusion_ctl_init(&c, sim_req, NULL);
    R.nlog = 0; r = aa_fusion_radio_start(&c);
    {
        const char *const w[] = {"STREAM 0", "HCLK 1 3000", "HCLK 9 0", "HCLK 10 0", "STREAM 61"};
        CHECK(r == 0 && logis(w, 5) && R.rate == AA_FUSION_RATE_STOCK && !memcmp(R.taps, aa_fusion_taps_stock, sizeof R.taps), "the defaults: the receiver's rate word and taps left as they are"); if (!logis(w, 5)) logdump();
    }
    aa_fusion_radio_stop(&c); CHECK(stock(), "stop (defaults)");
    /* ---- frames ---- */
    aa_fusion_frame_t f;
    size_t n = mkframe(7, 3, 2016, 0x40, 0x00, 0, 0);
    CHECK(aa_fusion_parse(fb, n, &f) == 0 && f.seq == 7 && f.unit == 3 && f.k == 2016 && f.kind == 0 && !f.tail && f.p256 == 40u * 256u + 70u && f.rate_word == AA_FUSION_RATE && f.e90_a == 0x1234 && f.e90_b == 0x11234 && f.pairs == fb + 78 && rd32(f.pairs + 4) == 0x01020305u, "a dual frame");
    n = mkframe(8, 4, 2016, 0x40, 0x15, 900, 30);
    CHECK(aa_fusion_parse(fb, n, &f) == 0 && f.kind == 1 && f.tail == 1 && f.policy == 1 && f.level_a == 900 && f.level_b == 30, "a single-A frame with the probe tail, policy 1");
    CHECK(aa_fusion_parse(fb, n - 1, &f) == -3, "short frame");
    n = mkframe(8, 4, 2016, 0x40, 0x03, 0, 0); CHECK(aa_fusion_parse(fb, n, &f) == -3, "kind 3 without the counter-source bit is not a kind");
    fb[64] = 0x07; wr32(fb + 16, 0x5678); wr32(fb + 60, 0x15678);
    CHECK(aa_fusion_parse(fb, n, &f) == 0 && f.kind == 3 && f.chain == 7 && f.e90_a_end == 0x5678 && f.e90_b_end == 0x15678, "the counter source (a test), chained, end stamps");
    {   /* the order from the end stamps: floor((B - A) / 10) e90 ticks; sure only for a CPU-armed unit off a boundary */
        struct { uint8_t ch; uint32_t ea, eb; int o, conf; const char *what; } T[] = {
            {0x00, 1000, 1006, 0, 2, "armed, B 6 ticks after A: 0, sure"}, {0x00, 1000, 1012, 1, 2, "armed, 12: 1, sure"},
            {0x00, 1000, 1010, 1, 1, "armed, 10 (a boundary): 1, likely"}, {0x00, 1000, 1009, 0, 1, "armed, 9: 0, likely"},
            {0x03, 1000, 1023, 2, 1, "chained, 23: 2, likely"}, {0x01, 1000, 988, -2, 1, "chained, -12: -2, likely"},
            {0x01, 1000, 1095, 9, 0, "chained, 95: 9, no estimate (the order moves inside such units)"},
            {0x01, 1703930u, 2, 0, 1, "chained, across e90's wrap (B 9 ticks after A): 0"}, {0x08, 1000, 1006, 0, 0, "end stamps after probe tails: none"},
            {0x00, 0, 0, 0, 0, "no end stamps (an image before them): none"}, {0x00, 1703937u, 5, 0, 0, "a stamp out of e90's range: none"}};
        for (unsigned i = 0; i < sizeof T / sizeof T[0]; i++) {
            n = mkframe(20 + i, 5, 2016, 0x40, 0, 0, 0); fb[64] = T[i].ch; wr32(fb + 16, T[i].ea); wr32(fb + 60, T[i].eb);
            CHECK(aa_fusion_parse(fb, n, &f) == 0 && f.order == T[i].o && f.order_conf == T[i].conf, "order: %s (got %d conf %d)", T[i].what, f.order, f.order_conf);
        }
        n = mkframe(9, 0, 0, 0x44, 0x10, 0, 0); wr32(fb + 16, 1000); wr32(fb + 60, 1012);
        CHECK(aa_fusion_parse(fb, n, &f) == 1 && f.order_conf == 0, "order: an error frame has none");
    }
    n = mkframe(8, 4, 100, 0x40, 0, 0, 0); CHECK(aa_fusion_parse(fb, n, &f) == -3, "k not a multiple of 32");
    n = mkframe(9, 0, 0, 0x44, 0x10, 0, 0); CHECK(aa_fusion_parse(fb, n, &f) == 1 && f.error == 85, "an error frame");
    n = mkframe(9, 0, 2016, 0, 0, 0, 0); memcpy(fb, "AAD1", 4); CHECK(aa_fusion_parse(fb, n, &f) == -1, "AAD1 is not ours");
    n = mkframe(9, 0, 2016, 0, 0, 0, 0); fb[24] = 59; CHECK(aa_fusion_parse(fb, n, &f) == -2, "mode 59 is not ours");
    CHECK(aa_fusion_parse(fb, 40, &f) == -1, "too short for a header");
    /* the counters and the hook */
    aa_fusion_reset(); aa_fusion_set_hook(hook, &hook_n);
    for (uint32_t s = 0; s < 10; s++) { if (s == 4) continue; n = mkframe(s, s, 2016, s == 6 ? 0x42 : 0x40, s >= 7 ? 0x16 : 0, s >= 7 ? 10 : 0, s >= 7 ? 1000 : 0); aa_fusion_frame(fb, n, 0); }
    n = mkframe(10, 0, 0, 0x44, 0, 0, 0); aa_fusion_frame(fb, n, 0);
    n = mkframe(0, 0, 2016, 0x40, 0, 0, 0); aa_fusion_frame(fb, n, 0);   /* (the stream restarted) */
    n = mkframe(1, 1, 2016, 0x40, 0, 0, 0); fb[27] = 12; aa_fusion_frame(fb, n, 0);   /* (not ours: counted bad, not hooked) */
    aa_fusion_stats_t s; aa_fusion_stats(&s);
    CHECK(s.frames == 11 && s.pairs == 10u * 2016u && s.seq_gaps == 1 && s.unit_gaps == 1 && s.restarts == 1 && s.errors == 1 && s.last_error == 85 && s.broken == 1 && s.bad == 1,
          "counters: frames %llu pairs %llu seq gaps %llu unit gaps %llu restarts %llu errors %llu (%u) broken %llu bad %llu", (unsigned long long)s.frames, (unsigned long long)s.pairs,
          (unsigned long long)s.seq_gaps, (unsigned long long)s.unit_gaps, (unsigned long long)s.restarts, (unsigned long long)s.errors, s.last_error, (unsigned long long)s.broken, (unsigned long long)s.bad);
    CHECK(s.kind[0] == 7 && s.kind[2] == 3 && s.tails == 3 && s.level_a == 10 && s.level_b == 1000 && s.rate_word == AA_FUSION_RATE, "kinds %llu / %llu / %llu, tails %llu, levels %u %u", (unsigned long long)s.kind[0], (unsigned long long)s.kind[1], (unsigned long long)s.kind[2], (unsigned long long)s.tails, s.level_a, s.level_b);
    CHECK(hook_n == 11 && s.hooked == 11 && hook_seq == 0 && hook_p == fb, "hook: %d calls", hook_n);
    aa_fusion_set_hook(NULL, NULL); n = mkframe(1, 1, 2016, 0x40, 0, 0, 0); aa_fusion_frame(fb, n, 0);
    CHECK(hook_n == 11, "no hook: counted only");
    /* each antenna's level (aa_fusion_amp): every 16th pair from the 8th, low half A, high half B in dual units */
    {
        uint64_t sm[2] = {0, 0}, cn[2] = {0, 0}, kp[2] = {0, 0};
        n = mkframe(30, 1, 2016, 0x40, 0x00, 0, 0);
        for (uint32_t i = 0; i < 2016; i++) { fb[78 + 4 * i] = 10; fb[79 + 4 * i] = (uint8_t)-20; fb[80 + 4 * i] = 3; fb[81 + 4 * i] = i == 8 ? 127 : 1; }
        CHECK(aa_fusion_amp(fb, n, sm, cn, kp) == 2u * 126u && cn[0] == 126 && cn[1] == 126 && sm[0] == 126u * 30u && sm[1] == 125u * 4u + 130u && kp[0] == 0 && kp[1] == 1,
              "levels, dual: A %llu / %llu B %llu / %llu rails %llu %llu", (unsigned long long)sm[0], (unsigned long long)cn[0], (unsigned long long)sm[1], (unsigned long long)cn[1], (unsigned long long)kp[0], (unsigned long long)kp[1]);
        fb[76] = 0x02; memset(sm, 0, sizeof sm); memset(cn, 0, sizeof cn); memset(kp, 0, sizeof kp);
        CHECK(aa_fusion_amp(fb, n, sm, cn, kp) == 252u && cn[0] == 0 && cn[1] == 252, "levels, units of B: both halves B");
        fb[76] = 0x01; memset(cn, 0, sizeof cn);
        CHECK(aa_fusion_amp(fb, n, sm, cn, kp) == 252u && cn[0] == 252 && cn[1] == 0, "levels, units of A: both halves A");
        fb[76] = 0x03; fb[64] = 4; memset(cn, 0, sizeof cn);
        CHECK(aa_fusion_amp(fb, n, sm, cn, kp) == 0 && cn[0] == 0 && cn[1] == 0, "levels: the counter source counts nothing");
        n = mkframe(9, 0, 0, 0x44, 0x10, 0, 0); CHECK(aa_fusion_amp(fb, n, sm, cn, kp) == 0, "levels: an error frame counts nothing");
        n = mkframe(9, 0, 2016, 0, 0, 0, 0); fb[24] = 59; CHECK(aa_fusion_amp(fb, n, sm, cn, kp) == 0 && cn[0] == 0, "levels: not ours");
        /* sel / auto: a single unit with the probe tail: the other antenna from its level (900 -> 1.2 x 30 = 36, 16 samples' weight) */
        n = mkframe(31, 2, 2016, 0x40, 0x4d, 400, 900); memset(sm, 0, sizeof sm); memset(cn, 0, sizeof cn); memset(kp, 0, sizeof kp);
        { aa_fusion_frame_t g; CHECK(aa_fusion_parse(fb, n, &g) == 0 && g.kind == 1 && g.tail == 1 && g.near == 1 && g.policy == 4, "sel frame: kind 1, tail, bit 3, policy 4"); }
        CHECK(aa_fusion_amp(fb, n, sm, cn, kp) == 252u + 16u && cn[0] == 252 && cn[1] == 16 && sm[1] == 16u * 36u, "levels, A + tail: B from the tail (%llu / %llu)", (unsigned long long)sm[1], (unsigned long long)cn[1]);
        fb[76] = 0x4e; memset(sm, 0, sizeof sm); memset(cn, 0, sizeof cn);
        CHECK(aa_fusion_amp(fb, n, sm, cn, kp) == 252u + 16u && cn[1] == 252 && cn[0] == 16 && sm[0] == 16u * 24u, "levels, B + tail: A from the tail (400 -> 24)");
        /* the counters: antenna switches between single units in a row, units chosen from the unit before */
        aa_fusion_reset(); const int kinds[6] = {0x4d, 0x4e, 0x4e, 0x45, 0x4d, 0x10};
        for (int u = 0; u < 6; u++) { n = mkframe(40 + (uint32_t)u, 10 + (uint32_t)u, 2016, 0x40, (uint8_t)kinds[u], 100, 100); aa_fusion_frame(fb, n, 0); }
        aa_fusion_stats_t z; aa_fusion_stats(&z);
        CHECK(z.switches == 2 && z.near == 4 && z.policy == 1, "switches %llu (2), chosen from the unit before %llu (4)", (unsigned long long)z.switches, (unsigned long long)z.near);
    }
    printf(fails ? "%d FAILURES\n" : "PASS (pair stream host side: start / renew / restart / stop / refusals undone / options; AAP1 parser, the order estimate, counters, hook, each antenna's level)\n", fails);
    return fails ? 1 : 0;
}
