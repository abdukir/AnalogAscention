// SPDX-License-Identifier: GPL-3.0-or-later
// Nothing old on the screen. The decoder runs on the reader's thread (mode 59, one frame of 271.8 us a read), and with
// room to spare every field is decoded and shown. This only steps in when the reader has fallen behind the radio for good:
//
// - a frame that waited longer than OLD in the driver, with another behind it, is not decoded, nor those after it, until
//   the reader is within FRESH of the radio or nothing more waits. The decoder counts its lines on over the hole.
//   Before, the driver's queue filled up and the picture stayed that much behind.
// - only where that happened AND the decoder really took nearly all of its core (LOAD: the clock lowered by heat), or an
//   eighth of the stream was thrown away (MANY), over a
//   whole look of half a second, twice running, one field of two is decoded, at the worst one of four. A little late
//   for another reason (somebody else on the core): nothing but the first rule.
// - all of them again as soon as a frame costs EASED of what it did when they did not fit (the clock is up again), else
//   when the cost says they fit and 5 s are over; it is remembered when they did not after all: 20 s, 80 s, up to 10
//   minutes. (Each try that fails is seen: half a second at twice the rate.)
//
// All of it on the reader's thread.
#ifndef AA_LATE_H
#define AA_LATE_H
#include <stdint.h>
#include <string.h>
#define LATE_FRAME_US 271.8
#define LATE_OLD_NS 20000000ll
#define LATE_FRESH_NS 2500000ll
#define LATE_LOOK 1840                 // frames: 0.5 s
#define LATE_LOAD 0.93                 // of the core, by the thread's CPU time: over it the decoder is what is too slow
#define LATE_MANY 0.125               // or this much of the stream thrown away, whoever has the core: whole fields left out look better than pieces
#define LATE_FITS 0.88                 // all fields again when a frame's cost says they would take less
#define LATE_BAN_MIN 10                // looks before they are tried again, four times as many each time it did not last
#define LATE_BAN_MAX 1280
#define LATE_EASED 0.85
#define LATE_MARGIN 12                 // frames before the next field's start where decoding begins again

typedef struct {
    int n;                             // one field of n is decoded (1, 2, 4)
    int late, skip, look, hard, ban, banned, drops;
    uint64_t fields;
    double cost_us, fail_us;           // CPU time a decoded frame takes, over the last look; the same when it did not fit
    unsigned long c_all, c_shed, c_late;
} aa_late_t;

static inline void late_init(aa_late_t *s) { memset(s, 0, sizeof *s); s->n = 1; }
static inline int late_ask(const aa_late_t *s, int64_t now_ns, int64_t rx_ns) { return s->late || (rx_ns > 0 && now_ns - rx_ns > LATE_OLD_NS); }
// A frame came that the radio finished at rx_ns (0: not known), more: another waits behind it. 1: decode it.
static inline int late_take(aa_late_t *s, int64_t now_ns, int64_t rx_ns, int more) {
    const int64_t age = rx_ns > 0 && now_ns > rx_ns ? now_ns - rx_ns : 0;
    s->c_all++; s->look++;
    if (!more || age < LATE_FRESH_NS) s->late = 0; else if (age > LATE_OLD_NS) s->late = 1;
    if (s->late) { s->c_late++; s->drops++; if (s->skip > 0) s->skip--; return 0; }
    if (s->skip > 0) { s->skip--; s->c_shed++; return 0; }
    return 1;
}
// The frame was decoded. picture: line and field lock; fields: the fields finished so far.
static inline void late_field(aa_late_t *s, int picture, int pal, uint64_t fields) {
    const int ended = fields != s->fields; s->fields = fields;
    if (!picture) { s->skip = 0; return; }                    // (it is looked for with all there is)
    if (ended && s->n > 1) s->skip = (int)((s->n - 1) * (pal ? 73.6 : 61.4)) - LATE_MARGIN;
}
static inline int late_due(const aa_late_t *s) { return s->look >= LATE_LOOK; }
// Every look: the CPU time the thread took over it, the frames decoded in it.
static inline void late_look(aa_late_t *s, double cpu_us, unsigned long decoded) {
    const double load = cpu_us / (s->look * LATE_FRAME_US);
    if (decoded) s->cost_us = cpu_us / (double)decoded;
    s->hard = s->drops && (load > LATE_LOAD || s->drops > LATE_MANY * s->look) ? s->hard + 1 : 0;
    s->look = s->drops = 0;
    if (s->ban > 0) s->ban--;
    if (s->hard >= 2 && s->n < 4) {
        s->n *= 2; s->hard = 0;
        s->banned = s->banned ? 4 * s->banned > LATE_BAN_MAX ? LATE_BAN_MAX : 4 * s->banned : LATE_BAN_MIN;
        s->ban = s->banned; s->fail_us = s->cost_us;
    } else if (s->n > 1 && (s->ban <= 0 || s->cost_us < LATE_EASED * s->fail_us) && s->cost_us / LATE_FRAME_US * (s->n == 2 ? 1.0 : 0.6) < LATE_FITS) { s->n /= 2; s->skip = 0; }
    else if (s->n == 1 && !s->hard && s->banned > LATE_BAN_MIN) s->banned--;
}
#endif
