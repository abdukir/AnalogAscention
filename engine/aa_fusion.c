// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention. The two-antenna pair stream's frames and radio requests: see aa_fusion.h.
#ifndef AA_FUSION
#define AA_FUSION 1
#endif
#include "aa_fusion.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* bandwidth/fir/req/w20a.req (report 10's follow-up): BB+0x210 .. 0x290 for the 20 MS/s rate: -1.7 dB at 9.0 MHz,
   -4 dB at 9.5 - 9.8 (measured on the box, 2026-12-16) */
const uint32_t aa_fusion_w20a[AA_FUSION_NTAPS] = {
    0x00000000, 0x00000000, 0x00010000, 0xffff0000, 0x00020001, 0xfffdfffe, 0x00040003, 0xfffafffa, 0x00070009, 0xfff8fff2,
    0x00090014, 0xfff7ffe4, 0x00080025, 0xfffbffcf, 0x00000040, 0x0008ffaf, 0xffec0064, 0x0025ff86, 0xffc50092, 0x0059ff54,
    0xff8000c8, 0x00b1ff1b, 0xff110103, 0x013dfedf, 0xfe60013f, 0x0221fea5, 0xfd350176, 0x03b8fe73, 0xfae301a2, 0x0786fe4e,
    0xf30a01be, 0x2786fe3a, 0x00003ffe};
/* the radio's own taps at code 4 (bandwidth/fir/req/w20_restore.req, read back on the box by rfir): written back only
   if the words read at the start were ours already (a run before that did not end) */
const uint32_t aa_fusion_taps_stock[AA_FUSION_NTAPS] = {
    0x0000ffff, 0x00000001, 0xfffffffd, 0x00020004, 0xfffbfffb, 0x00090005, 0xfff2fffb, 0x00130002, 0xffe70003, 0x001dfff5,
    0xffe20016, 0x001cffdb, 0xffed0036, 0x0003ffb8, 0x00160059, 0xffc9ff9a, 0x0060006b, 0xff70ff9a, 0x00c20051, 0xff0effd6,
    0x011affef, 0xfece0063, 0x0133ff35, 0xfeee0146, 0x00c5fe2f, 0xffbe0268, 0xff76fcff, 0x01b70397, 0xfc83fbe0, 0x06660494,
    0xf381fb13, 0x28600525, 0x00003ac8};

static uint32_t rd32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static void wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

/* ---- the frames ---- */
#define AA_FUSION_E90_PERIOD 1703937   /* e90 wraps here (a 100 MHz counter) */
/* the channels' order from the end stamps (aa_fusion.h: order, order_conf) */
static void aa_fusion_order(aa_fusion_frame_t *f)
{
    f->order = 0; f->order_conf = 0;
    if (!f->chain && !f->e90_a_end && !f->e90_b_end) return;                     /* (an image without end stamps) */
    if (f->e90_a_end >= AA_FUSION_E90_PERIOD || f->e90_b_end >= AA_FUSION_E90_PERIOD || (f->chain & 8)) return;
    int d = (int)f->e90_b_end - (int)f->e90_a_end;
    if (d > AA_FUSION_E90_PERIOD / 2) d -= AA_FUSION_E90_PERIOD; else if (d < -AA_FUSION_E90_PERIOD / 2) d += AA_FUSION_E90_PERIOD;
    const int o = d >= 0 ? d / 10 : -((-d + 9) / 10), m = d - 10 * o;            /* floor(d / 10), m = d mod 10 */
    f->order = o;
    if ((f->chain & 1) && (o > 8 || o < -8)) { f->order_conf = 0; return; }
    f->order_conf = (f->chain & 1) || m == 0 || m == 9 ? 1 : 2;
}
int aa_fusion_parse(const uint8_t *p, size_t len, aa_fusion_frame_t *f)
{
    memset(f, 0, sizeof *f);
    if (len < 78 || memcmp(p, "AAP1", 4)) return -1;
    if (p[24] != AA_FUSION_MODE || p[27] != 16) return -2;
    f->seq = rd32(p + 4); f->k = rd32(p + 8); f->unit = rd32(p + 12); f->t0 = rd32(p + 20); f->flags = p[25];
    f->p256 = rd32(p + 28); f->cyc = rd32(p + 32); f->rate_word = rd32(p + 36); f->e90_a = rd32(p + 40); f->e90_b = rd32(p + 44);
    f->e90_a_end = rd32(p + 16); f->e90_b_end = rd32(p + 60); f->chain = p[64];
    f->items0 = rd16(p + 48); f->items1 = rd16(p + 50); f->breaks = rd32(p + 52); f->level_a = rd16(p + 56); f->level_b = rd16(p + 58);
    f->misa = p[65]; f->pack16 = rd16(p + 66); f->busy = rd32(p + 68); f->full = rd32(p + 72); f->sources = p[76];
    f->kind = p[76] & 3; f->tail = (p[76] >> 2) & 1; f->near = (p[76] >> 3) & 1; f->policy = (p[76] >> 4) & 7;
    if (f->flags & 4) { f->error = (int)f->cyc; return f->k == 0 ? 1 : -3; }
    if ((f->kind == 3 && !(f->chain & 4)) || f->k < 64 || f->k > 4096 || (f->k & 31) || len < 78 + 4 * (size_t)f->k) return -3;
    f->pairs = p + 78;
    aa_fusion_order(f);
    return 0;
}
static aa_fusion_hook_fn hook; static void *hook_user;
static aa_fusion_stats_t st; static uint32_t last_seq, last_unit; static int have_seq, have_unit, last_kind = -1;
void aa_fusion_set_hook(aa_fusion_hook_fn fn, void *user) { hook_user = user; __atomic_store_n(&hook, fn, __ATOMIC_RELEASE); }
void aa_fusion_reset(void) { memset(&st, 0, sizeof st); have_seq = have_unit = 0; last_kind = -1; }
void aa_fusion_stats(aa_fusion_stats_t *s) { *s = st; }
void aa_fusion_frame(const uint8_t *p, size_t len, int64_t t_rd)
{
    aa_fusion_frame_t f;
    const int r = aa_fusion_parse(p, len, &f);
    if (r < 0) { st.bad++; return; }
    st.frames++;
    if (have_seq && f.seq > last_seq + 1) st.seq_gaps += f.seq - last_seq - 1;
    else if (have_seq && f.seq <= last_seq) { st.restarts++; have_unit = 0; }   /* (a restarted stream counts from 0 again) */
    last_seq = f.seq; have_seq = 1;
    if (r == 1) { st.errors++; st.last_error = (uint32_t)f.error; have_unit = 0; }
    else {
        if (have_unit && f.unit > last_unit + 1) st.unit_gaps += f.unit - last_unit - 1;
        if (have_unit && f.unit == last_unit + 1 && (f.kind == 1 || f.kind == 2) && (last_kind == 1 || last_kind == 2) && f.kind != last_kind) st.switches++;
        last_kind = f.kind; st.near += f.near;
        last_unit = f.unit; have_unit = 1;
        st.pairs += f.k; st.broken += (f.flags & 2) != 0; st.kind[f.kind]++; st.tails += f.tail; st.chained += f.chain & 1; st.order_conf[f.order_conf]++;
        st.p256 = f.p256; st.rate_word = f.rate_word; st.policy = f.policy;
        if (f.level_a || f.level_b) { st.level_a = f.level_a; st.level_b = f.level_b; }
    }
    const aa_fusion_hook_fn h = __atomic_load_n(&hook, __ATOMIC_ACQUIRE);
    if (h) { st.hooked++; h(hook_user, p, len, &f, t_rd); }
}
uint32_t aa_fusion_amp(const uint8_t *p, size_t len, uint64_t s[2], uint64_t n[2], uint64_t k[2])
{
    aa_fusion_frame_t f;
    if (aa_fusion_parse(p, len, &f) != 0 || f.kind == 3) return 0;
    const int lo = f.kind == 2 ? 1 : 0, hi = f.kind == 1 ? 0 : 1;
    uint32_t c = 0;
    if (f.tail && (f.kind == 1 || f.kind == 2)) {   /* (the other antenna: only its probe tail's level, mean I^2 + Q^2 -> |I| + |Q| ~ 1.2 sqrt, 16 samples' weight) */
        const uint32_t lv = f.kind == 1 ? f.level_b : f.level_a; uint32_t r = 0;
        while ((r + 1) * (r + 1) <= lv) r++;
        const int x = f.kind == 1 ? 1 : 0;
        s[x] += 16u * (uint64_t)((r * 6u + 2u) / 5u); n[x] += 16; c += 16;
    }
    for (uint32_t i = 8; i < f.k; i += 16) {
        const uint8_t *q = f.pairs + 4 * i;
        for (int h = 0; h < 2; h++) {
            const int vi = abs((int8_t)q[2 * h]), vq = abs((int8_t)q[2 * h + 1]), x = h ? hi : lo;
            s[x] += (uint64_t)(vi + vq); n[x]++; k[x] += vi >= 126 || vq >= 126; c++;
        }
    }
    return c;
}

/* ---- the radio's side ---- */
static int env_i(const char *n, int d) { const char *e = getenv(n); return e && *e ? atoi(e) : d; }
// HCLK op 10's a as the radio takes it (fuse.inc): bits [15:0]; 0x20 / 0x40 / 0x80 (the units' old timing / quiet with
// the pack in the gap / quiet with the write-back in the gap) one at most, and only with 1 (no chaining: quiet units);
// quiet units: [13:8] channel 1's enable delay / 4 cycles (0: 4 cycles, 63: none), 0x4000 the first quiet image's USB
// wait, 0x8000 a frame as one USB transfer (no planned window)
int aa_fusion_opt_ok(int a) {
    const int q = a & 0xe0;
    return a >= 0 && !(a & ~0xffff) && (!q || ((a & 1) && !(q & (q - 1))));
}

void aa_fusion_ctl_init(aa_fusion_ctl_t *c, aa_fusion_req_fn req, void *u)
{
    memset(c, 0, sizeof *c);
    c->req = req; c->u = u;
    c->hclk = env_i("AA_FUSION_HCLK", 1) != 0; c->rate = env_i("AA_FUSION_RATE", 0) != 0; c->taps = env_i("AA_FUSION_TAPS", 0) != 0;
    const int dm = env_i("AA_FUSION_DEADMAN_MS", 3000); c->dead_ms = dm < 1000 ? 1000u : dm > 120000 ? 120000u : (uint32_t)dm;
    const char *p = getenv("AA_FUSION_POLICY");
    c->policy = !p || !*p ? 0 : !strcmp(p, "dual") ? 0 : !strcmp(p, "auto") ? 1 : !strcmp(p, "a") || !strcmp(p, "A") ? 2 : !strcmp(p, "b") || !strcmp(p, "B") ? 3 : !strcmp(p, "sel") ? 4 : atoi(p) >= 0 && atoi(p) <= 4 ? atoi(p) : 0;
    { const int h = env_i("AA_FUSION_SEL_HYS", 0), d = env_i("AA_FUSION_SEL_DWELL", 0), a = env_i("AA_FUSION_AVG", -1);
      c->sel_hys = h >= 1 && h <= 300 ? (uint32_t)h : 0u; c->sel_dwell = d >= 1 && d <= 1000 ? (uint32_t)d : 0u; c->avg = a >= 0 && a <= 3 ? (uint32_t)a + 1u : 0u; }
    const int hy = env_i("AA_FUSION_HY", 0), fl = env_i("AA_FUSION_FLOOR", 0);
    c->hy = hy >= 101 && hy <= 1000 ? (uint32_t)hy : 0u; c->floor = fl >= 1 && fl <= 16384 ? (uint32_t)fl : 0u;
    const int op = env_i("AA_FUSION_OPT", -1), n0 = env_i("AA_FUSION_N0", 0), n1 = env_i("AA_FUSION_N1", 0);
    c->opt = aa_fusion_opt_ok(op) ? op : op == -1 && (c->policy == 1 || c->policy == 4) ? 1 : 0;
    { const int ml = env_i("AA_FUSION_LOOP", 0); c->mloop = ml >= 1 && ml <= 16 ? (uint32_t)ml : 0u; } c->n0 = n0 >= 1 && n0 <= 3 ? (uint32_t)n0 : 0u; c->n1 = n1 >= 1 && n1 <= 3 ? (uint32_t)n1 : 0u;
    c->last_step = "-";
}
static int stream_req(aa_fusion_ctl_t *c, uint32_t mode, uint32_t n)
{
    uint8_t in[12], o[16]; uint32_t got = 0;
    wr32(in, mode); wr32(in + 4, 0); wr32(in + 8, n);
    return c->req(c->u, AA_FUSION_REQ_STREAM, in, 12, o, sizeof o, &got);
}
static int hclk_req(aa_fusion_ctl_t *c, uint32_t op, uint32_t a, uint32_t b, uint32_t cc)
{
    uint8_t in[20], o[64]; uint32_t got = 0;
    wr32(in, 0x4b43524du); wr32(in + 4, op); wr32(in + 8, a); wr32(in + 12, b); wr32(in + 16, cc);
    memset(o, 0, sizeof o);
    const int r = c->req(c->u, AA_FUSION_REQ_HCLK, in, 20, o, sizeof o, &got);
    for (int i = 0; i < 16; i++) c->hclk_reply[i] = 4 * (uint32_t)i + 4 <= got ? rd32(o + 4 * i) : 0;
    return r;
}
static int peek(aa_fusion_ctl_t *c, uint32_t off, uint32_t n, uint32_t *v)
{
    uint8_t in[8], o[4 * AA_FUSION_NTAPS]; uint32_t got = 0;
    if (n > AA_FUSION_NTAPS) return -22;
    wr32(in, 0x0a110000u + off); wr32(in + 4, n);
    const int r = c->req(c->u, AA_FUSION_REQ_PEEK, in, 8, o, sizeof o, &got);
    if (r) return r;
    if (got < 4 * n) return -5;
    for (uint32_t i = 0; i < n; i++) v[i] = rd32(o + 4 * i);
    return 0;
}
/* POKE with the radio's read-back: n words from BB+off, 16 a request; every word read back as written, else -5 */
static int poke(aa_fusion_ctl_t *c, uint32_t off, uint32_t n, const uint32_t *v)
{
    for (uint32_t i0 = 0; i0 < n; i0 += 16) {
        const uint32_t m = n - i0 < 16 ? n - i0 : 16;
        uint8_t in[8 + 12 * 16], o[64]; uint32_t got = 0;
        wr32(in, m); wr32(in + 4, 1);
        for (uint32_t i = 0; i < m; i++) { wr32(in + 8 + 12 * i, off + 4 * (i0 + i)); wr32(in + 12 + 12 * i, v[i0 + i]); wr32(in + 16 + 12 * i, 0xffffffffu); }
        const int r = c->req(c->u, AA_FUSION_REQ_POKE, in, 8 + 12 * m, o, sizeof o, &got);
        if (r) return r;
        if (got < 4 * m) return -5;
        for (uint32_t i = 0; i < m; i++) if (rd32(o + 4 * i) != v[i0 + i]) return -5;
    }
    return 0;
}
/* HCLK op 9 as the radio takes it: policies 0 .. 3 hy, floor; 4 (sel) hys, dwell; both the running mean in c [18:16] */
static int policy_req(aa_fusion_ctl_t *c)
{
    const uint32_t a = (uint32_t)c->policy, b = a == 4 ? c->sel_hys : c->hy, cc = (a == 4 ? c->sel_dwell : c->floor) | c->avg << 16;
    return hclk_req(c, 9, a, b, cc);
}
#define STEP(name, expr) do { c->last_step = name; const int r_ = (expr); if (r_) { c->last_status = r_; goto fail; } } while (0)
int aa_fusion_radio_start(aa_fusion_ctl_t *c)
{
    c->last_status = 0;
    STEP("STREAM 0", stream_req(c, 0, 0));
    c->streaming = 0;
    if (!c->have_old && (c->rate || c->taps)) {   /* (once a run: a restart must not take our own words for the radio's) */
        STEP("PEEK 0x20c", peek(c, 0x20c, 1, &c->rate_old));
        STEP("PEEK taps", peek(c, 0x210, AA_FUSION_NTAPS, c->taps_old));
        if (c->rate_old == AA_FUSION_RATE) c->rate_old = AA_FUSION_RATE_STOCK;
        if (!memcmp(c->taps_old, aa_fusion_w20a, sizeof c->taps_old)) memcpy(c->taps_old, aa_fusion_taps_stock, sizeof c->taps_old);
        c->have_old = 1;
    }
    if (c->hclk) { STEP("HCLK raise 300", hclk_req(c, 1, 300, c->dead_ms, 0)); c->raised = 1; }
    STEP("HCLK policy", policy_req(c));
    STEP("HCLK options", hclk_req(c, 10, (uint32_t)c->opt, c->n0 | c->mloop << 8, c->n1));
    if (c->taps) { c->taps_set = 1; STEP("POKE taps w20a", poke(c, 0x210, AA_FUSION_NTAPS, aa_fusion_w20a)); }
    if (c->rate) { const uint32_t w = AA_FUSION_RATE; c->rate_set = 1; STEP("POKE 0x20c", poke(c, 0x20c, 1, &w)); }
    STEP("STREAM 61", stream_req(c, AA_FUSION_MODE, AA_FUSION_N));
    c->streaming = 1; c->last_step = "running";
    return 0;
fail:;
    const int r = c->last_status; const char *s = c->last_step;
    aa_fusion_radio_stop(c);
    c->last_status = r; c->last_step = s;
    return r;
}
int aa_fusion_radio_renew(aa_fusion_ctl_t *c)
{
    if (!c->raised) return 0;
    const int r = hclk_req(c, 2, 0, c->dead_ms, 0);
    if (r == -1) c->raised = 0;                  /* (the radio lowered it: its dead man, or mode 61 stopped) */
    return r;
}
int aa_fusion_radio_policy(aa_fusion_ctl_t *c, int policy)
{
    c->policy = policy >= 0 && policy <= 4 ? policy : 0;
    return policy_req(c);
}
void aa_fusion_radio_stop(aa_fusion_ctl_t *c)
{
    (void)stream_req(c, 0, 0);                   /* (mode 61 off; the radio lowers a raised clock as it stops) */
    c->streaming = 0;
    if (c->raised || c->hclk) { (void)hclk_req(c, 3, 0, 0, 0); c->raised = 0; }
    if (c->rate_set) { if (!poke(c, 0x20c, 1, &c->rate_old)) c->rate_set = 0; }
    if (c->taps_set) { if (!poke(c, 0x210, AA_FUSION_NTAPS, c->taps_old)) c->taps_set = 0; }
}

/* ---- the automatic choice of the source (host side): see aa_fusion.h ---- */
#include <math.h>
static double env_d(const char *n, double d) { const char *e = getenv(n); return e && *e ? atof(e) : d; }
void aa_fusion_auto_init(aa_fusion_auto_t *a) { aa_fusion_auto_init_rule(a, 0); }
void aa_fusion_auto_init_rule(aa_fusion_auto_t *a, int rule)
{
    memset(a, 0, sizeof *a);
    {   /* (the rule: AA_FUSION_AUTO_RULE; an AA_FUSION_AUTO_DWELL_MS without it keeps its old meaning, rule 0) */
        const char *r = getenv("AA_FUSION_AUTO_RULE"), *d = getenv("AA_FUSION_AUTO_DWELL_MS");
        a->rule = r && *r ? atoi(r) == 1 : d && *d ? 0 : rule == 1;
        const int dm = env_i("AA_FUSION_AUTO_DIP_MS", 2000), dn = env_i("AA_FUSION_AUTO_DIP_MIN_MS", 300), de = env_i("AA_FUSION_AUTO_DIP_EV", 2);
        const int fm = env_i("AA_FUSION_AUTO_FAST_MS", 100), ff = env_i("AA_FUSION_AUTO_FAST_FOR_MS", 2000);
        a->dip_ms = dm >= 0 && dm <= 60000 ? (uint32_t)dm : 2000u;
        a->dip_min_ms = dn >= 0 && dn <= (int)a->dip_ms ? (uint32_t)dn : (a->dip_ms < 300u ? a->dip_ms : 300u);
        a->dip_ev = de >= 0 && de <= 1000 ? (uint32_t)de : 2u;
        a->fast_ms = fm >= 20 && fm <= 10000 ? (uint32_t)fm : 100u; a->fast_for_ms = ff >= 0 && ff <= 60000 ? (uint32_t)ff : 2000u;
    }
    const char *p = getenv("AA_FUSION_POLICY");
    const int dflt = !p || !*p || !strcmp(p, "host");
    a->on = env_i("AA_FUSION_AUTO", dflt) != 0;
    a->in_db = env_d("AA_FUSION_AUTO_IN", 3.0); a->out_db = env_d("AA_FUSION_AUTO_OUT", 4.5);
    a->gap_db = env_d("AA_FUSION_AUTO_GAP", 3.0); a->gap_out_db = env_d("AA_FUSION_AUTO_GAPOUT", 1.5);
    a->fade_db = env_d("AA_FUSION_AUTO_FADE", 2.0); a->alpha = env_d("AA_FUSION_AUTO_ALPHA", 1.0 / 16);
    if (!(a->alpha > 0 && a->alpha <= 1)) a->alpha = 1.0 / 16;
    const int pm = env_i("AA_FUSION_AUTO_PROBE_MS", 250), pn = env_i("AA_FUSION_AUTO_PROBE_N", 8), dw = env_i("AA_FUSION_AUTO_DWELL_MS", 20);
    a->probe_ms = pm >= 20 && pm <= 10000 ? (uint32_t)pm : 250u; a->probe_n = pn >= 2 && pn <= 256 ? (uint32_t)pn : 8u;
    a->dwell_ms = dw >= 0 && dw <= 5000 ? (uint32_t)dw : 20u; a->min_n = 32; a->probe_to_ms = 60;
    { const int pf = env_i("AA_FUSION_AUTO_PROBE_FAR_MS", 1000); a->probe_far_ms = pf >= (int)a->probe_ms && pf <= 10000 ? (uint32_t)pf : a->probe_ms; }
    a->far_db = env_d("AA_FUSION_AUTO_FAR", 6.0); a->next_ms = a->probe_ms; a->rise_db = env_d("AA_FUSION_AUTO_RISE", 6.0);
    a->hold = env_i("AA_FUSION_AUTO_HOLD", 1) != 0;
    a->want = 0; a->state = 0; a->ant = 1; a->last_kind = -1;
    a->health = env_i("AA_FUSION_AUTO_HEALTH", 1) != 0;
    a->h_n = env_d("AA_FUSION_AUTO_HEALTH_N", 8.0); if (!(a->h_n >= 1 && a->h_n <= 1000)) a->h_n = 8.0;
    a->h_tau_ms = env_d("AA_FUSION_AUTO_HEALTH_TAU_MS", 1000.0); if (!(a->h_tau_ms >= 20 && a->h_tau_ms <= 60000)) a->h_tau_ms = 1000.0;
    { const int h = env_i("AA_FUSION_AUTO_HEALTH_HOLD_MS", 1000), hm = env_i("AA_FUSION_AUTO_HEALTH_HOLD_MAX_MS", 16000), tr = env_i("AA_FUSION_AUTO_HEALTH_TRY_MS", 2000), mu = env_i("AA_FUSION_AUTO_HEALTH_MUTE_MS", 10000);
      a->h_hold_ms = h >= 100 && h <= 600000 ? (uint32_t)h : 1000u; a->h_hold_max_ms = hm >= (int)a->h_hold_ms && hm <= 600000 ? (uint32_t)hm : a->h_hold_ms * 16u;
      a->h_try_ms = tr >= 100 && tr <= 600000 ? (uint32_t)tr : 2000u; a->h_mute_ms = mu >= 0 && mu <= 600000 ? (uint32_t)mu : 10000u; }
    a->h_settle_ms = 200; a->hold_cur = a->h_hold_ms;
    a->hsel = env_i("AA_FUSION_AUTO_HSEL", 1) != 0;
}
void aa_fusion_auto_health(aa_fusion_auto_t *a, uint64_t events) { __atomic_store_n(&a->hev, events, __ATOMIC_RELAXED); }
/* (the decoder's health, a step: the events since the last taken - counted while both antennas are read and the last
   move is h_settle_ms past, and while on one antenna by the rule; the dual's count leaks with h_tau_ms. Returns 1 when
   the dual is to be left now) */
static int health_step(aa_fusion_auto_t *a, int64_t t_us)
{
    const uint64_t ev = __atomic_load_n(&a->hev, __ATOMIC_RELAXED);
    if (!a->hev_ok) { a->hev_ok = 1; a->hev_seen = ev; a->t_hs = t_us; a->t_move = t_us + 800000; return 0; }   /* (the start: the first lock's own losses not counted, 1 s) */
    const uint64_t de = ev >= a->hev_seen ? ev - a->hev_seen : 0;   /* (a count that went back: the decoder anew - nothing) */
    a->hev_seen = ev;
    const double dt = (double)(t_us - a->t_hs) * 1e-3; a->t_hs = t_us;
    if (dt > 0) a->hs *= dt < 8 * a->h_tau_ms ? exp(-dt / a->h_tau_ms) : 0.0;
    const int settled = t_us - a->t_move >= (int64_t)a->h_settle_ms * 1000;
    if (a->state == 0 && !a->dsel) { if (settled) a->hs += (double)de; }
    else if (a->hx && settled) a->hx_ev += de;                   /* (on one antenna, or the decoder's selection, by the rule) */
    const int trying = a->t_try && t_us - a->t_try < (int64_t)a->h_try_ms * 1000;   /* (a try of both after a failure: half the count is enough, 3 at least) */
    const double n = trying ? (a->h_n * 0.5 > 3 ? a->h_n * 0.5 : 3) : a->h_n;
    return a->state == 0 && !a->dsel && t_us >= a->t_mute && a->hs >= n && a->rn[0] >= a->min_n && a->rn[1] >= a->min_n;
}
double aa_fusion_cn_db(double r)
{
    const double s = r < 2.0 ? sqrt(2.0 - r) : 0.0;            /* S / m2 for a constant envelope: m4 = 2 m2^2 - S^2 */
    const double c = s >= 0.999 ? 999.0 : s / (1.0 - s);
    return c > 0.1 ? 10.0 * log10(c) : -10.0;
}
int aa_fusion_mom(const aa_fusion_frame_t *f, double r[2], int *kind)
{
    if (!f->pairs || f->error || f->kind > 2 || f->k < 64) return 0;
    *kind = f->kind;
    int32_t si[2] = {0, 0}, sq[2] = {0, 0}; int n = 0;
    for (uint32_t i = 4; i < f->k; i += 8, n++) {               /* (every 8th pair: 252 of 2016) */
        const int8_t *q = (const int8_t *)(f->pairs + 4 * i);
        si[0] += q[0]; sq[0] += q[1]; si[1] += q[2]; sq[1] += q[3];
    }
    if (n < 8) return 0;
    double m2[2] = {0, 0}, m4[2] = {0, 0}; const double mi[2] = {(double)si[0] / n, (double)si[1] / n}, mq[2] = {(double)sq[0] / n, (double)sq[1] / n};
    for (uint32_t i = 4; i < f->k; i += 8) {
        const int8_t *q = (const int8_t *)(f->pairs + 4 * i);
        for (int h = 0; h < 2; h++) { const double x = q[2 * h] - mi[h], y = q[2 * h + 1] - mq[h], e = x * x + y * y; m2[h] += e; m4[h] += e * e; }
    }
    if (f->kind == 0) {                                          /* (dual: channel 0 A, channel 1 B) */
        int m = 0;
        for (int h = 0; h < 2; h++) if (m2[h] > 4.0 * n) { r[h] = m4[h] * n / (m2[h] * m2[h]); m |= 1 << h; }
        return m;
    }
    const int x = f->kind == 1 ? 0 : 1; const double M2 = m2[0] + m2[1], M4 = m4[0] + m4[1];   /* (one antenna on both channels) */
    if (!(M2 > 8.0 * n)) return 0;
    r[x] = M4 * 2 * n / (M2 * M2);
    return 1 << x;
}
static int pol_of(int ant) { return ant ? 3 : 2; }
int aa_fusion_auto_step(aa_fusion_auto_t *a, int kind, const double r[2], int mask, int64_t t_us)
{
    if (!a->on) return a->want;
    a->units++;
    if (kind >= 0 && kind <= 2) { a->kinds[kind]++; if (a->last_kind >= 0 && kind != a->last_kind) a->kind_changes++; a->last_kind = kind; }
    if (!a->t_state) { a->t_state = a->t_probe = t_us; }
    a->t_last = t_us;
    for (int h = 0; h < 2; h++) if (mask & 1 << h) {
        a->r[h] = a->rn[h] ? a->r[h] + a->alpha * (r[h] - a->r[h]) : r[h]; a->rn[h]++;
        if (a->state == 2 && kind == 0) { a->pr[h] += r[h]; a->pn[h]++; }
    }
    const double ca = aa_fusion_cn_db(a->r[0]), cb = aa_fusion_cn_db(a->r[1]);
    for (int h = 0; h < 2; h++) if (mask & 1 << h) {             /* (rule 1: each antenna's time under in_db - a moment of both down does not end the other's dip -, the mark of one found unusable) */
        if ((h ? cb : ca) < a->in_db) { if (!a->dn_t[h]) { a->dn_t[h] = t_us; a->ev_dn[h] = __atomic_load_n(&a->hev, __ATOMIC_RELAXED); } }
        else { a->dn_t[h] = 0; a->dead &= ~(1 << h); }
    }
    if (a->health) {                                             /* the decoder's health (aa_fusion.h) */
        if (a->hpend && a->state == 0) { a->hpend = 0; a->t_try = t_us; a->h_tries++; }   /* (both again after an exit to one antenna, by whatever path: a try) */
        if (health_step(a, t_us)) {                              /* the dual failing: the decoder's selection first, or the better antenna alone */
            const uint32_t h2 = a->hold_cur * 2 > a->h_hold_max_ms ? a->h_hold_max_ms : a->hold_cur * 2;
            if (a->t_try && t_us - a->t_try < (int64_t)a->h_try_ms * 1000) a->hold_cur = h2;   /* (failing a try again: the hold doubled) */
            else { a->hold_cur = a->h_hold_ms; a->sel_bad = 0; }                                  /* (a dual that held: the rule from its start) */
            { const double cs = (double)(t_us - a->t_move) * 1e-6 - a->h_settle_ms * 1e-3; a->hx_span = cs < a->h_tau_ms * 1e-3 ? (cs > 0.05 ? cs : 0.05) : a->h_tau_ms * 1e-3; }   /* (the dual's rate: its count over the time it was counted, at most tau) */
            a->hx = 1; a->hpend = !(a->hsel && !a->sel_bad); a->hs_x = a->hs; a->hx_ev = 0; a->hs = 0; a->t_try = 0; a->t_move = a->t_hx = t_us; a->h_exits++;
            if (a->hsel && !a->sel_bad) { a->dsel = 1; a->hstage = 1; a->h_sels++; return a->want; }   /* (both antennas still read: no radio change) */
            const int s = cb > ca;
            a->hstage = 2; a->state = 1; a->ant = s; a->want = pol_of(s); a->ref = s ? cb : ca; a->t_state = a->t_probe = t_us; a->cond = 0; a->fade = 0; a->next_ms = a->probe_ms; a->to_single++;
            return a->want;
        }
        if (a->hx && a->hstage == 1 && t_us - a->t_hx >= (int64_t)a->hold_cur * 1000) {   /* the selection's hold over */
            const double hold_s = a->hold_cur * 1e-3 - a->h_settle_ms * 1e-3, rs = (double)a->hx_ev / (hold_s > 0.1 ? hold_s : 0.1), rd = a->hs_x / a->hx_span;
            a->dsel = 0;
            if (2 * rs >= rd && a->state == 0) {                 /* (the selection failing as often: the better antenna alone, the dual's rate kept for the next comparison) */
                const int s = cb > ca;
                a->hstage = 2; a->hpend = 1; a->sel_bad = 1; a->hx_ev = 0; a->t_move = a->t_hx = t_us;   /* (the selection no help: one antenna at once next time, until a dual holds) */
                a->state = 1; a->ant = s; a->want = pol_of(s); a->ref = s ? cb : ca; a->t_state = a->t_probe = t_us; a->cond = 0; a->fade = 0; a->next_ms = a->probe_ms; a->to_single++;
                return a->want;
            }
            a->hx = 0; a->hstage = 0; a->t_move = t_us;
            if (a->state == 0) { a->hpend = 0; a->t_try = t_us; a->h_tries++; }   /* (the interleaved dual again, as a try) */
        }
        if (a->hx && a->hstage == 2 && a->state == 1 && t_us - a->t_hx >= (int64_t)a->hold_cur * 1000) {   /* the hold over */
            const double hold_s = a->hold_cur * 1e-3 - a->h_settle_ms * 1e-3, rs = (double)a->hx_ev / (hold_s > 0.1 ? hold_s : 0.1), rd = a->hs_x / a->hx_span;
            const double own = a->ant ? cb : ca, oth = a->ant ? ca : cb;
            a->hx = 0; a->hstage = 0;
            if (!(oth < a->in_db && own - oth >= a->gap_db)) {   /* (else the figures alone keep this antenna: as without the rule) */
                a->state = 0; a->want = 0; a->t_state = a->t_move = t_us; a->cond = 0; a->to_dual++;
                if (2 * rs >= rd) { a->t_mute = t_us + (int64_t)a->h_mute_ms * 1000; a->hold_cur = a->h_hold_ms; a->h_mutes++; a->hpend = 0; }   /* (one antenna no better: the signal's trouble) */
                else { a->hpend = 0; a->t_try = t_us; a->h_tries++; }
                return a->want;
            }
        }
    }
    const int64_t dt_state = t_us - a->t_state;
    if (a->state == 0) {                                         /* both antennas: one alone when the other is far down */
        if (a->rn[0] < a->min_n || a->rn[1] < a->min_n) return a->want;
        const int s = cb > ca; const double x = s ? cb : ca, y = s ? ca : cb;
        const int c = y < a->in_db && x - y >= a->gap_db;
        if (c && !a->cond) { a->cond = 1; a->t_cond = t_us; a->cx0 = x; a->cs = s; }
        else if (!c) a->cond = 0;
        /* (a fast drop - pit mode coming on: both antennas fall, one a little before the other; the one still up was
           taken alone and left 25 ms later for the other, A -> both -> B in 45 ms (fuseauto X4, 2026-12-17). So the
           dwell starts again while the better one is falling too or the better one changes: the choice goes once,
           straight to the antenna that stays up, or holds both. AA_FUSION_AUTO_HOLD=0: as before) */
        if (c && a->hold && (s != a->cs || x < a->cx0 - a->fade_db)) { a->t_cond = t_us; a->cx0 = x; a->cs = s; a->holds++; }
        int go = c && t_us - a->t_cond >= (int64_t)a->dwell_ms * 1000;
        if (a->rule == 1 && !(a->dead >> (s ^ 1) & 1)) {        /* (through the dips: one antenna alone only for one persistently unusable; one
                                                                     already found so, not usable since, goes by the 20 ms rule: a dip of the other is not a new wait) */
            const int o = s ^ 1; const int64_t held = a->dn_t[o] ? t_us - a->dn_t[o] : 0; const uint64_t ev = __atomic_load_n(&a->hev, __ATOMIC_RELAXED);
            const int fail = a->dip_ev > 0 && held >= (int64_t)a->dip_min_ms * 1000 && ev >= a->ev_dn[o] && ev - a->ev_dn[o] >= a->dip_ev;
            go = c && (held >= (int64_t)a->dip_ms * 1000 || fail);
            if (go) { if (held >= (int64_t)a->dip_ms * 1000) a->dip_long++; else a->dip_fail++; a->dead |= 1 << (s ^ 1); }
        }
        if (go && a->rule == 1) a->t_left = t_us;
        if (go) {
            a->state = 1; a->ant = s; a->want = pol_of(s); a->ref = x; a->t_state = a->t_probe = t_us; a->cond = 0; a->to_single++; a->fade = 0; a->t_move = t_us;
            a->next_ms = y < 0 && x - y >= a->far_db ? a->probe_far_ms : a->probe_ms;
        }
        return a->want;
    }
    if (a->state == 1) {                                         /* one antenna: probes of the other */
        const double own = a->ant ? cb : ca;
        const int fade = (mask & 1 << a->ant) && own < a->ref - a->fade_db && dt_state > 20000;
        const int rise = (mask & 1 << a->ant) && a->rise_db > 0 && own > a->ref + a->rise_db && dt_state > 20000;   /* (the signal has changed: the other antenna may have too) */
        const uint32_t nm = a->rule == 1 && a->t_left && t_us - a->t_left < (int64_t)a->fast_for_ms * 1000 && a->fast_ms < a->next_ms ? a->fast_ms : a->next_ms;   /* (rule 1: back quickly after a long dip) */
        if (fade || rise || t_us - a->t_probe >= (int64_t)nm * 1000) {
            a->state = 2; a->want = 0; a->t_probe = t_us; a->pr[0] = a->pr[1] = 0; a->pn[0] = a->pn[1] = 0; a->probes++; a->fade = fade; if (fade) a->fade_probes++;
        }
        return a->want;
    }
    /* probing: probe_n dual units, then the choice from their figures */
    if (a->pn[0] >= a->probe_n && a->pn[1] >= a->probe_n) {
        const double pa = aa_fusion_cn_db(a->pr[0] / a->pn[0]), pb = aa_fusion_cn_db(a->pr[1] / a->pn[1]);
        a->r[0] = a->pr[0] / a->pn[0]; a->r[1] = a->pr[1] / a->pn[1];   /* (the probe's figures as they are: the other antenna's were old) */
        const double own = a->ant ? pb : pa, oth = a->ant ? pa : pb;
        if ((oth >= a->out_db || own - oth < a->gap_out_db) && !a->hx) { a->state = 0; a->want = 0; a->t_state = t_us; a->cond = 0; a->to_dual++; a->t_move = t_us; }   /* (hx: not before the health rule's hold is over) */
        else if (oth - own >= a->gap_db && own < a->in_db) { a->ant ^= 1; a->state = 1; a->want = pol_of(a->ant); a->ref = oth; a->t_state = a->t_probe = t_us; a->swaps++; a->next_ms = own < 0 && oth - own >= a->far_db ? a->probe_far_ms : a->probe_ms; a->t_move = t_us; }
        else { a->state = 1; a->want = pol_of(a->ant); a->ref = own; a->t_probe = t_us; a->next_ms = oth < 0 && own - oth >= a->far_db ? a->probe_far_ms : a->probe_ms; }
    } else if (t_us - a->t_probe >= (int64_t)a->probe_to_ms * 1000) {   /* (no dual units came: back as it was) */
        a->state = 1; a->want = pol_of(a->ant); a->t_probe = t_us; a->probe_fail++;
    }
    return a->want;
}
static aa_fusion_auto_t au; static int au_init, au_dsel;
static aa_fusion_auto_ev_t au_ev[64]; static uint64_t au_evn;
void aa_fusion_auto_reset(void) { aa_fusion_auto_init_rule(&au, 1);   /* (rule 1 by default: the owner's decision after the weak-stage fixes, 2026-12-20; aa_fusion.h) */ __atomic_store_n(&au_dsel, 0, __ATOMIC_RELEASE); __atomic_store_n(&au_init, 1, __ATOMIC_RELEASE); }
void aa_fusion_auto_frame(const uint8_t *p, size_t len, int64_t t_us)
{
    if (!au_init || !au.on) return;
    aa_fusion_frame_t f; double r[2] = {0, 0}; int kind = -1;
    if (aa_fusion_parse(p, len, &f) != 0) return;
    const int m = aa_fusion_mom(&f, r, &kind);
    const int s0 = au.state, a0 = au.ant, d0 = au.dsel; const uint64_t hx0 = au.h_exits, ht0 = au.h_tries, hm0 = au.h_mutes;
    const int w = aa_fusion_auto_step(&au, kind, r, m, t_us);
    if (au.dsel != d0) __atomic_store_n(&au_dsel, au.dsel, __ATOMIC_RELEASE);
    if (au.dsel && !d0) {                                         /* (the decoder's selection on: logged as a move to both, why 4) */
        aa_fusion_auto_ev_t *e = &au_ev[au_evn & 63]; e->t_us = t_us; e->from = 0; e->to = 0; e->ant = au.ant; e->why = 4;
        e->cn_a = (float)aa_fusion_cn_db(au.r[0]); e->cn_b = (float)aa_fusion_cn_db(au.r[1]);
        __atomic_store_n(&au_evn, au_evn + 1, __ATOMIC_RELEASE);
    }
    if ((au.state != s0 || au.ant != a0) && au.state != 2 && !(s0 == 2 && au.state == 1 && au.ant == a0)) {   /* (a move, not a probe's start or end) */
        aa_fusion_auto_ev_t *e = &au_ev[au_evn & 63]; e->t_us = t_us; e->from = s0 == 2 ? 1 : s0; e->to = au.state; e->ant = au.ant;
        e->why = au.h_exits != hx0 ? 1 : au.h_tries != ht0 ? 2 : au.h_mutes != hm0 ? 3 : 0;
        e->cn_a = (float)aa_fusion_cn_db(au.r[0]); e->cn_b = (float)aa_fusion_cn_db(au.r[1]);
        __atomic_store_n(&au_evn, au_evn + 1, __ATOMIC_RELEASE);
    }
    __atomic_store_n(&au.want, w, __ATOMIC_RELEASE);
}
void aa_fusion_auto_health_set(uint64_t events) { aa_fusion_auto_health(&au, events); }
int aa_fusion_auto_want(void) { return au_init && au.on ? __atomic_load_n(&au.want, __ATOMIC_ACQUIRE) : -1; }
int aa_fusion_auto_dsel(void) { return au_init && au.on ? __atomic_load_n(&au_dsel, __ATOMIC_ACQUIRE) : 0; }
void aa_fusion_auto_get(aa_fusion_auto_t *a) { *a = au; }
int aa_fusion_auto_events(uint64_t *seen, aa_fusion_auto_ev_t *ev, int max)
{
    const uint64_t n = __atomic_load_n(&au_evn, __ATOMIC_ACQUIRE); int k = 0;
    if (n - *seen > 64) *seen = n - 64;
    while (*seen < n && k < max) { ev[k++] = au_ev[*seen & 63]; (*seen)++; }
    return k;
}
