// SPDX-License-Identifier: GPL-3.0-or-later
// Part of AnalogAscention.
// ---------------------------------------------------------------- sound: the FM sound subcarrier on DMA wide
// Included by dma_wide.inc. Off by default (ardsp_audio_set(0)): then nothing here runs and no frame's work changes.
//
// An analog video transmitter with a microphone puts the sound on an FM subcarrier (6.5 MHz, some 6.0 MHz; +-25 kHz
// or so of sound deviation) that frequency-modulates the 5.8 GHz carrier together with the picture. So it is in the
// demodulated frequency: DMA wide's uniform 22.4 MS/s frequency g (dma_wide.inc, step 3) holds everything up to
// 11.2 MHz, each native sample the mean frequency of the read step it lies in (one-native steps pass 6.5 MHz at 0.87,
// two-native steps at 0.53 x 1.22: an amplitude ripple, which FM does not hear).
//   1. workers (dmau_add, per frame, where g is made): g times the subcarrier's conjugate from a table (the table's
//      phase is the native sample's absolute index, so it runs on across frames; 224 natives = 100 kHz steps: 6.5, 6.0,
//      5.5, 4.5 MHz all fit), summed over blocks of 112 natives. The blocks lie on the absolute native count; the plan
//      gives each frame its own stretch [au_a, au_b) of it (the frames' buffers overlap), the sums of a block that two
//      frames share add up (atomic adds into a ring of blocks). Integers: the same sums on NEON, x86 and ARDSP_SCALAR.
//   2. whoever plays the sound (ardsp_audio_read: one thread, the application's sound thread) takes the blocks below
//      the in-order mark (ardsp_audio_done, the tracker after it consumed the frame; 200 kHz, complex) through a
//      notch at 100 kHz (why: a 6.5 MHz table makes 32.5 turns in 112 natives, so the picture's mean level leaves
//      +-1.3 of itself in the blocks, alternating: a steady line 100 kHz beside the subcarrier, as strong as a sound
//      carrier, which the fine tuning's search took for one. Tried instead: each block's mean taken out - 1.7 dB more
//      sound noise, that correction is a 100 kHz square wave that mixes the picture's 55 - 145 kHz in; Hann windows of
//      224 in the workers - as good, twice the workers' time; plain sums of pairs - a tilt over the channel, a
//      subcarrier 50 kHz off lost 6 dB), then the fine tuning (NCO), a 31-tap channel filter (+-45 kHz)
//      to 100 kHz, the squelch (the amplitude's spread: a carrier's is steady, noise's is not), the discriminator, a
//      polyphase low pass to 48 kHz whose ratio the player trims (the radio's clock against the HDMI sink's), the
//      de-emphasis, a DC stop.
// Cost: 1. two multiply-adds a native sample (22.4 M a second over the workers); 2. about 8 M multiply-adds and 100 k
// arctangents a second on the reader's thread. Delay: 0.25 ms of filters (the frames' way to the tracker comes first).
#define AU_D 112                                    // native samples a block (200 kHz)
#define AU_P 224                                    // the subcarrier table's period, natives (steps of 100 kHz)
#define AU_RB 32768                                 // blocks in the ring (164 ms)
#define AU_CT 31                                    // channel filter taps (at 200 kHz)
#define AU_RT 24                                    // resampler taps a phase (at 100 kHz)
#define AU_RP 64                                    // its phases
#define AU_TL (AU_P + AU_D + 16)
static struct {
    const int16_t *tab;                             // (atomic) NULL: off; else cos [0, AU_TL), -sin [AU_TL, 2 AU_TL), Q15
    int16_t tb[2][2 * AU_TL]; int cur, khz;
    int32_t re[AU_RB], im[AU_RB];                   // (atomic adds: workers; taken and cleared: the reader)
    int64_t mark;                                   // (atomic) native samples below it are summed (in frame order)
    int64_t p_end; int p_have;                      // the plan's: where the last frame's stretch ended
    uint32_t gen;                                   // (atomic) set / restart count: the reader starts afresh
    // ---- the reader's
    int r_have; uint32_t r_gen; int64_t rd;         // next block to take
    float ch[AU_CT]; float hr[2 * AU_CT], hi[2 * AU_CT]; int hp, odd;
    float pr, pi;                                   // the sample before (discriminator)
    float qr, qi, zr, zi;                           // the notch: the block before, its output before
    float rt[AU_RP + 1][AU_RT]; float fh[2 * AU_RT]; int fp; double pos, step, trim;
    float de_a, de_y, dc_x, dc_y, gain;
    double sm, sm2; int sn; int open, hang; float ramp, sq_open, sq_close; float cv, lvl;
    float nr, ni, wr, wi; int nn; double fo, fsum; int afc, scan_i, shut;   // the fine tuning: NCO, its offset (Hz), the discriminator's sum, the search
    int init;
    double fs; volatile double fs_want; float lvl_k;                // the blocks' rate the reader is set up for (200 kHz: the workers'); asked for (ardsp_audio_ext_rate, atomic)
    uint64_t blocks, resyncs, samples, clipped;
} dmau;

void ardsp_audio_set(int khz) {
    if (khz <= 0) { __atomic_store_n(&dmau.tab, NULL, __ATOMIC_RELEASE); dmau.khz = 0; __atomic_add_fetch(&dmau.gen, 1, __ATOMIC_RELEASE); return; }
    const int m = (khz + 50) / 100;                 // (cycles in AU_P natives)
    if (m < 1 || m >= AU_P / 2) return;
    if (dmau.khz == m * 100 && __atomic_load_n(&dmau.tab, __ATOMIC_ACQUIRE)) return;
    int16_t *t = dmau.tb[dmau.cur ^ 1];
    for (int i = 0; i < AU_TL; i++) { const double a = 2 * M_PI * (double)((i * m) % AU_P) / AU_P; t[i] = (int16_t)lrint(32767.0 * cos(a)); t[AU_TL + i] = (int16_t)lrint(-32767.0 * sin(a)); }
    dmau.cur ^= 1; dmau.khz = m * 100;
    __atomic_store_n(&dmau.tab, t, __ATOMIC_RELEASE); __atomic_add_fetch(&dmau.gen, 1, __ATOMIC_RELEASE);
}
int ardsp_audio_khz(void) { return __atomic_load_n(&dmau.tab, __ATOMIC_ACQUIRE) ? dmau.khz : 0; }
void ardsp_audio_trim(double ppm) { dmau.trim = ppm < -2000 ? -2000 : ppm > 2000 ? 2000 : ppm; }

// ---- the plan's part (dmaw_plan_samples, frames in order): this frame's stretch of the absolute native count.
// nat_first: buf[npre]'s native index (the run's first record), nat_last: the last record's. The stretch ends 40
// natives before the last record (g is final there: bridged stretches are 40 at most; the next frame has them in its
// pre tail of 64 records) and starts where the frame before's ended, or 24 natives in after a fresh start.
static void dmau_plan(ardsp_dplan_t *pl, int cont, int64_t nat_first, int64_t nat_last) {
    pl->au_lo = NULL;
    const int16_t *t = __atomic_load_n(&dmau.tab, __ATOMIC_ACQUIRE);
    if (!t) { dmau.p_have = 0; return; }
    const int64_t b = nat_last - 40;
    int64_t a = cont && dmau.p_have && dmau.p_end <= nat_first && nat_first - dmau.p_end < 2048 ? dmau.p_end : nat_first + 24;
    if (a < 0 || b <= a) return;                    // (a short frame: the next one takes it from where this one would have)
    pl->au_lo = t; pl->au_a = a; pl->au_b = b; pl->au_n0 = nat_first;
    dmau.p_end = b; dmau.p_have = 1;
}
// ---- the workers' part: natives abs .. abs + cnt (g[0] = native abs) into their blocks
static inline void dmau_add(const int16_t *lo, const int16_t *restrict g, int64_t abs, int cnt) {
    while (cnt > 0) {
        const int64_t blk = abs / AU_D; const int off = (int)(abs - blk * AU_D), ph = (int)(abs % AU_P);
        const int m = AU_D - off < cnt ? AU_D - off : cnt;
        const int16_t *restrict c = lo + ph, *restrict s = lo + AU_TL + ph;
        int32_t sr = 0, si = 0;
        for (int i = 0; i < m; i++) { sr += ((int32_t)g[i] * c[i] + 16384) >> 15; si += ((int32_t)g[i] * s[i] + 16384) >> 15; }
        __atomic_fetch_add(&dmau.re[blk & (AU_RB - 1)], sr, __ATOMIC_RELAXED); __atomic_fetch_add(&dmau.im[blk & (AU_RB - 1)], si, __ATOMIC_RELAXED);
        g += m; abs += m; cnt -= m;
    }
}
// ---- in frame order, after the frame's work is in (the tracker; dmaperf): its stretch is summed
void ardsp_audio_done(const ardsp_dplan_t *pl) {
    if (!pl->au_lo) return;
    if (pl->au_b > __atomic_load_n(&dmau.mark, __ATOMIC_RELAXED) || pl->au_b < __atomic_load_n(&dmau.mark, __ATOMIC_RELAXED) - 4096) __atomic_store_n(&dmau.mark, pl->au_b, __ATOMIC_RELEASE);
}

// ---- test: a synthetic sound subcarrier put into the records' I / Q (the carrier's phase turned by D / fsc sin(theta) at
// each read's native time, theta the subcarrier's phase with a test tone's FM on it), before the frame's work sees them.
// ARDSP_AUDIO_INJ=fsc_kHz,D_kHz,tone_Hz,dev_kHz[,1]: D the subcarrier's deviation of the main carrier, dev the tone's
// of the subcarrier; ,1: only the upper sideband (as behind a channel filter that cuts the other). Changes the picture's
// samples too (slightly): for sound tests only. It costs the plan's thread ~17 ns a read (28 % of an A55 core live, which
// the box does not have: frames are dropped). ,2: the subcarrier's own contribution added to the finished block sums in
// the reader instead (no cost; the noise and the picture's leak are the live samples' own): for live tests of the
// reader and the output.
static void dmau_inject(dtl4_out_t *o) {
    // (integers and tables: it runs on the plan's thread live, 16 M reads a second. The carrier turned by the small angle
    // b sin(theta): I -= Q b sin, Q += I b sin; the subcarrier's phase the native index times a 32-bit step, the
    // tone's FM phase every 8 reads, all from tables of 4096)
    static int on = -1, ssb; static double fsc, D, tone, adev; static int16_t C14[4096], S14[4096]; static float T[4096]; static int32_t bq; static uint32_t dphi;
    if (on < 0) {
        const char *e = getenv("ARDSP_AUDIO_INJ"); on = e && sscanf(e, "%lf,%lf,%lf,%lf,%d", &fsc, &D, &tone, &adev, &ssb) >= 4 && fsc >= 100 && tone > 0;
        if (on && ssb == 2) on = 0;
        if (on) {
            bq = (int32_t)lrint(D / fsc * 32768.0 * (ssb ? 0.5 : 1.0)); dphi = (uint32_t)llrint(fsc * 1e3 / 22.4e6 * 4294967296.0);
            for (int i = 0; i < 4096; i++) { const double a = 2 * M_PI * i / 4096.0; T[i] = (float)sin(a); C14[i] = (int16_t)lrint(16384 * cos(a)); S14[i] = (int16_t)lrint(16384 * sin(a)); }
        }
    }
    if (!on || o->n <= 0 || o->nat0 < 0) return;
    uint16_t *x = (uint16_t *)o->xp; int64_t nat = o->nat0; uint32_t ph = (uint32_t)((uint64_t)nat * dphi);
    const double tw = tone / 22.4e6, mi = adev * 1e3 / tone / (2 * M_PI);   // (tone turns a native; its FM index in turns)
    int32_t cq = 16384, sq = 0;
    for (int q = 0; q < o->n; q++) {
        if (q) { const int st = 1 + o->gap[q]; nat += st; ph += (uint32_t)st * dphi; }
        if (!(q & 7)) {
            double tp = (double)nat * tw; tp -= floor(tp);
            double ft = mi * (double)T[(int)(tp * 4096.0) & 4095]; ft -= floor(ft);
            const int k = (int)(ft * 4096.0) & 4095; cq = C14[k]; sq = S14[k];
        }
        const int32_t ts_ = S14[ph >> 20], tc_ = C14[ph >> 20], s14 = (ts_ * cq + tc_ * sq) >> 14, I = (int8_t)(x[q] & 0xff), Q = (int8_t)(x[q] >> 8);
        int32_t i2, q2;
        if (ssb) {
            const int32_t c14 = (tc_ * cq - ts_ * sq) >> 14, ks = (bq * s14) >> 14, kc = (bq * c14) >> 14;
            i2 = I + ((I * kc - Q * ks + 16384) >> 15); q2 = Q + ((I * ks + Q * kc + 16384) >> 15);
        } else { const int32_t k = (bq * s14) >> 14; i2 = I - ((Q * k + 16384) >> 15); q2 = Q + ((I * k + 16384) >> 15); }
        i2 = i2 < -128 ? -128 : i2 > 127 ? 127 : i2; q2 = q2 < -128 ? -128 : q2 > 127 ? 127 : q2;
        x[q] = (uint16_t)((uint8_t)(int8_t)i2 | (uint16_t)((uint8_t)(int8_t)q2) << 8);
    }
}

// ---- another decoder's blocks (the fast one, aaf.c: its own sums over 81 read slots, 4.86 us, of its own frequency
// samples): the ring and the reader as they are, the reader set up for that block rate. ardsp_audio_ext_rate(hz,
// k): hz 0 = the workers' own 200 kHz; k: the subcarrier's deviation of the main carrier in kHz a unit of the
// channel's mean level (ardsp_audio_stat's dev_khz). ardsp_audio_ext: a finished block, in order; the blocks below
// and with it are whole.
void ardsp_audio_ext_rate(double hz, double k) { dmau.lvl_k = (float)k; dmau.fs_want = hz > 0 ? hz : 0.0; __atomic_add_fetch(&dmau.gen, 1, __ATOMIC_RELEASE); }
void ardsp_audio_ext(int64_t blk, int32_t re, int32_t im) {
    if (!__atomic_load_n(&dmau.tab, __ATOMIC_ACQUIRE)) return;
    __atomic_fetch_add(&dmau.re[blk & (AU_RB - 1)], re, __ATOMIC_RELAXED); __atomic_fetch_add(&dmau.im[blk & (AU_RB - 1)], im, __ATOMIC_RELAXED);
    __atomic_store_n(&dmau.mark, (blk + 1) * AU_D, __ATOMIC_RELEASE);
}

// ---- the reader
static void dmau_reader_init(void) {
    if (dmau.fs <= 0) dmau.fs = 200e3;
    // channel filter: windowed sinc, cutoff 50 kHz at 200 kHz (-6 dB; flat to ~40, down from ~60), Hamming, sum 1
    double s = 0, h[AU_CT];
    for (int i = 0; i < AU_CT; i++) { const double x = i - (AU_CT - 1) / 2.0, fc = 50e3 / dmau.fs; h[i] = (x == 0 ? 2 * fc : sin(2 * M_PI * fc * x) / (M_PI * x)) * (0.54 - 0.46 * cos(2 * M_PI * i / (AU_CT - 1))); s += h[i]; }
    for (int i = 0; i < AU_CT; i++) dmau.ch[i] = (float)(h[i] / s);
    // resampler: cutoff 13 kHz at 100 kHz in, AU_RP phases (phase p: the output AU_RT / 2 - 1 + p / AU_RP samples after
    // the window's first), Blackman, each phase's sum 1
    for (int p = 0; p <= AU_RP; p++) {
        double w[AU_RT], sw = 0;
        for (int j = 0; j < AU_RT; j++) {
            const double x = j - (AU_RT / 2 - 1) - (double)p / AU_RP, fc = 13e3 / (dmau.fs * 0.5), u = (x + AU_RT / 2) / AU_RT;
            const double win = u <= 0 || u >= 1 ? 0 : 0.42 - 0.5 * cos(2 * M_PI * u) + 0.08 * cos(4 * M_PI * u);
            w[j] = (fabs(x) < 1e-9 ? 2 * fc : sin(2 * M_PI * fc * x) / (M_PI * x)) * win; sw += w[j];
        }
        for (int j = 0; j < AU_RT; j++) dmau.rt[p][j] = (float)(w[j] / sw);
    }
    const double tau = getenv("ARDSP_AUDIO_DEEMPH") ? atof(getenv("ARDSP_AUDIO_DEEMPH")) * 1e-6 : 50e-6;   // (us; 0: none)
    dmau.de_a = tau > 0 ? (float)(1.0 - exp(-1.0 / (48000.0 * tau))) : 1.0f;
    // (full scale: +-50 kHz of sound deviation, so the usual +-25 kHz peaks at half; ARDSP_AUDIO_FS kHz)
    dmau.gain = (float)(32767.0 / ((getenv("ARDSP_AUDIO_FS") ? atof(getenv("ARDSP_AUDIO_FS")) : 50.0) * 1e3) * (dmau.fs * 0.5) / (2 * M_PI));
    // (squelch on the amplitude's spread over 10 ms, sd / mean: opens under 0.40, closes over 0.48; noise alone is 0.52
    // or more. ARDSP_AUDIO_SQ=hundredths to open (close 0.08 above), 0: always open)
    const double so = getenv("ARDSP_AUDIO_SQ") ? atof(getenv("ARDSP_AUDIO_SQ")) / 100.0 : 0.40;
    dmau.sq_open = (float)so; dmau.sq_close = (float)(so + 0.08);
    dmau.afc = getenv("ARDSP_AUDIO_AFC") ? atoi(getenv("ARDSP_AUDIO_AFC")) : 1;
    dmau.step = dmau.fs * 0.5 / 48000.0; dmau.init = 1;
}
// The fine tuning. A transmitter's sound subcarrier is a free oscillator: it may sit tens of kHz from its nominal
// frequency, more than the channel filter (+-45 kHz less the sound's +-25) lets by. So the blocks are turned by an NCO
// before the filter (fo Hz above the table's frequency). While the squelch is open fo follows the discriminator's mean
// (a twentieth of it every 10 ms: the sound itself has no mean); after 0.3 s closed it steps through 0, +-20, +-40,
// +-60 kHz, 30 ms each, until a carrier opens the squelch. ARDSP_AUDIO_AFC=0: fo stays (ARDSP_AUDIO_FO Hz, 0).
static void dmau_fo(double fo) {
    dmau.fo = fo < -80e3 ? -80e3 : fo > 80e3 ? 80e3 : fo;
    const double w = -2 * M_PI * dmau.fo / (dmau.fs > 0 ? dmau.fs : 200e3); dmau.wr = (float)cos(w); dmau.wi = (float)sin(w);
    if (dmau.nr == 0 && dmau.ni == 0) dmau.nr = 1;
}
static void dmau_reader_reset(int64_t rd) {
    memset(dmau.hr, 0, sizeof dmau.hr); memset(dmau.hi, 0, sizeof dmau.hi); memset(dmau.fh, 0, sizeof dmau.fh);
    dmau.hp = dmau.odd = dmau.fp = 0; dmau.pr = dmau.pi = 0; dmau.qr = dmau.qi = dmau.zr = dmau.zi = 0; dmau.pos = AU_RT; dmau.de_y = dmau.dc_x = dmau.dc_y = 0;
    dmau.sm = dmau.sm2 = 0; dmau.sn = 0; dmau.open = dmau.sq_open <= 0; dmau.hang = 0; dmau.ramp = 0; dmau.cv = 9; dmau.lvl = 0;
    memset(dmau.re, 0, sizeof dmau.re); memset(dmau.im, 0, sizeof dmau.im);   // (old sums; a worker's add lost here is one block's)
    dmau.rd = rd; dmau.r_have = 1;
    dmau.fsum = 0; dmau.scan_i = 0; dmau.shut = 0; dmau_fo(getenv("ARDSP_AUDIO_FO") ? atof(getenv("ARDSP_AUDIO_FO")) : 0.0);
}
// 48 kHz mono, 16 bit; up to max samples of what the frames have brought (one caller thread). Silence (zeros) while
// the squelch is closed: the samples still come, at the stream's pace.
int ardsp_audio_read(int16_t *pcm, int max) {
    if (!__atomic_load_n(&dmau.tab, __ATOMIC_ACQUIRE)) { dmau.r_have = 0; return 0; }
    {   // (the blocks' rate: the workers' 200 kHz, or another decoder's)
        const double fw = dmau.fs_want, fs = fw > 0 ? fw : 200e3;
        if (!dmau.init || fs != dmau.fs) { dmau.fs = fs; dmau_reader_init(); dmau.r_have = 0; }
    }
    const int64_t mb = __atomic_load_n(&dmau.mark, __ATOMIC_ACQUIRE) / AU_D;   // (blocks below mb are whole)
    const uint32_t gen = __atomic_load_n(&dmau.gen, __ATOMIC_ACQUIRE);
    if (!dmau.r_have || gen != dmau.r_gen) { dmau.r_gen = gen; dmau_reader_reset(mb); dmau.resyncs++; return 0; }
    // (the mark behind the reader, or more than 10 ms ahead of it: the frames' native count was set anew after lost
    // samples, or the frames stood still that long. On from the mark, the filters as they are: the stretch between is
    // not played late - the player's buffer is 15 ms, a burst after a stall would only fill it over - and the blocks
    // passed over are cleared, their sums would come round with the ring)
    if (mb < dmau.rd || mb - dmau.rd > 2000) {
        if (mb > dmau.rd && mb - dmau.rd < AU_RB) for (int64_t b = dmau.rd; b < mb; b++) { __atomic_store_n(&dmau.re[b & (AU_RB - 1)], 0, __ATOMIC_RELAXED); __atomic_store_n(&dmau.im[b & (AU_RB - 1)], 0, __ATOMIC_RELAXED); }
        else if (mb > dmau.rd) { memset(dmau.re, 0, sizeof dmau.re); memset(dmau.im, 0, sizeof dmau.im); }
        dmau.rd = mb; dmau.qr = dmau.qi = dmau.zr = dmau.zi = 0; dmau.resyncs++;
    }
    int n = 0;
    const double step = dmau.step * (1.0 + 1e-6 * dmau.trim);
    while (dmau.rd < mb && n + 2 <= max) {
        const int sl = (int)(dmau.rd & (AU_RB - 1)); dmau.rd++; dmau.blocks++;
        float br = (float)__atomic_exchange_n(&dmau.re[sl], 0, __ATOMIC_RELAXED), bi = (float)__atomic_exchange_n(&dmau.im[sl], 0, __ATOMIC_RELAXED);
        {   // (test, ARDSP_AUDIO_INJ=..,2: a subcarrier of D kHz at the table's frequency, the tone's FM on it: half its amplitude times the window's sum)
            static int on2 = -1; static float amp, T[4097]; static uint32_t tw; static double mi;
            if (on2 < 0) { double fsc = 0, D = 0, tone = 0, adev = 0; int m_ = 0; const char *e = getenv("ARDSP_AUDIO_INJ"); on2 = e && sscanf(e, "%lf,%lf,%lf,%lf,%d", &fsc, &D, &tone, &adev, &m_) == 5 && m_ == 2 && tone > 0;
                if (on2) { amp = (float)(D * 1e3 / 22.4e6 * 32768.0 * 0.25 * AU_D) /* (0.5: one of two sidebands of cos; 0.5: what holding g over the reads' steps leaves at 6.5 MHz, measured) */;
                    tw = (uint32_t)llrint(tone * AU_D / 22.4e6 * 4294967296.0); mi = adev * 1e3 / tone / (2 * M_PI); for (int i = 0; i <= 4096; i++) T[i] = (float)sin(2 * M_PI * i / 4096.0); } }
            if (on2) {      // (tables: it runs live on the sound thread)
                const uint32_t tp = (uint32_t)((uint64_t)(dmau.rd - 1) * tw); double ft = mi * (double)T[tp >> 20]; ft -= floor(ft);
                const int k = (int)(ft * 4096.0) & 4095; br += amp * T[(k + 1024) & 4095]; bi += amp * T[k];
            }
        }
        // (the notch: (1 + z^-1) / (1 + 0.9 z^-1), / 1.05: zero at 100 kHz, within 0.1 dB of level up to 80 kHz)
        { const float tr_ = br, ti_ = bi; br = (br + dmau.qr) * 0.95f - 0.9f * dmau.zr; bi = (bi + dmau.qi) * 0.95f - 0.9f * dmau.zi; dmau.qr = tr_; dmau.qi = ti_; dmau.zr = br; dmau.zi = bi; }
        const float xr = br * dmau.nr - bi * dmau.ni, xi = br * dmau.ni + bi * dmau.nr;   // (the NCO: e^(-j 2 pi fo t))
        { const float t = dmau.nr * dmau.wr - dmau.ni * dmau.wi; dmau.ni = dmau.nr * dmau.wi + dmau.ni * dmau.wr; dmau.nr = t; }
        if (!(++dmau.nn & 1023)) { const float m_ = 1.0f / sqrtf(dmau.nr * dmau.nr + dmau.ni * dmau.ni); dmau.nr *= m_; dmau.ni *= m_; }
        dmau.hr[dmau.hp] = dmau.hr[dmau.hp + AU_CT] = xr; dmau.hi[dmau.hp] = dmau.hi[dmau.hp + AU_CT] = xi;
        if (++dmau.hp == AU_CT) dmau.hp = 0;
        if ((dmau.odd ^= 1)) continue;
        // ---- 100 kHz: the channel filter's output, the squelch's sums, the discriminator
        const float *restrict ar = dmau.hr + dmau.hp, *restrict ai = dmau.hi + dmau.hp; float yr = 0, yi = 0;
        for (int i = 0; i < AU_CT; i++) { yr += dmau.ch[i] * ar[i]; yi += dmau.ch[i] * ai[i]; }
        const float a2 = yr * yr + yi * yi;
        dmau.sm += sqrtf(a2); dmau.sm2 += a2;
        if (++dmau.sn == 1000) {
            const double mean = dmau.sm / 1000, var = dmau.sm2 / 1000 - mean * mean; dmau.cv = mean > 0 ? (float)(sqrt(var > 0 ? var : 0) / mean) : 9; dmau.lvl = (float)mean;
            dmau.sm = dmau.sm2 = 0; dmau.sn = 0;
            if (dmau.sq_open <= 0) dmau.open = 1;
            else if (dmau.cv < dmau.sq_open && mean > 1) { dmau.open = 1; dmau.hang = 5; }
            else if (dmau.cv > dmau.sq_close && dmau.hang-- <= 0) { dmau.open = 0; dmau.hang = 0; }
            if (dmau.afc) {
                if (dmau.open) { dmau.shut = 0; if (dmau.cv < dmau.sq_close) dmau_fo(dmau.fo + 0.05 * dmau.fsum / 1000 * (dmau.fs * 0.5) / (2 * M_PI)); }
                else if (++dmau.shut >= 30 && dmau.shut % 3 == 0) { static const int16_t sc[7] = {0, 20, -20, 40, -40, 60, -60}; dmau.scan_i = (dmau.scan_i + 1) % 7; dmau_fo(1e3 * sc[dmau.scan_i]); }
            }
            dmau.fsum = 0;
        }
        const float dr = yr * dmau.pr + yi * dmau.pi, di = yi * dmau.pr - yr * dmau.pi; dmau.pr = yr; dmau.pi = yi;
        const float fm = (dr != 0 || di != 0) ? atan2f(di, dr) : 0;   // (radians a 100 kHz sample)
        dmau.fh[dmau.fp] = dmau.fh[dmau.fp + AU_RT] = fm; dmau.fsum += fm;
        if (++dmau.fp == AU_RT) dmau.fp = 0;
        dmau.pos -= 1.0;
        // ---- 48 kHz: the outputs that lie before the newest input (pos: inputs from the window's first to the output,
        // less AU_RT / 2 - 1)
        while (dmau.pos < 1.0) {
            const double fp_ = dmau.pos * AU_RP; const int p = (int)fp_; const float w1 = (float)(fp_ - p), w0 = 1.0f - w1;
            const float *restrict x = dmau.fh + dmau.fp, *restrict h0 = dmau.rt[p], *restrict h1 = dmau.rt[p + 1]; float s0 = 0, s1 = 0;
            for (int j = 0; j < AU_RT; j++) { s0 += h0[j] * x[j]; s1 += h1[j] * x[j]; }
            float v = (w0 * s0 + w1 * s1) * dmau.gain;
            dmau.de_y += dmau.de_a * (v - dmau.de_y); v = dmau.de_y;                       // de-emphasis
            const float y = v - dmau.dc_x + 0.9974f * dmau.dc_y; dmau.dc_x = v; dmau.dc_y = y;   // DC stop, 20 Hz
            dmau.ramp += dmau.open ? 1.0f / 240 : -1.0f / 240; dmau.ramp = dmau.ramp < 0 ? 0 : dmau.ramp > 1 ? 1 : dmau.ramp;   // (5 ms)
            float o = y * dmau.ramp;
            if (o > 32767.0f) { o = 32767.0f; dmau.clipped++; } else if (o < -32767.0f) { o = -32767.0f; dmau.clipped++; }
            pcm[n++] = (int16_t)lrintf(o); dmau.samples++;
            dmau.pos += step;
        }
    }
    return n;
}
void ardsp_audio_stat(ardsp_audio_stat_t *s) {
    s->khz = ardsp_audio_khz(); s->open = dmau.open && dmau.r_have; s->cv = dmau.cv;
    // (the subcarrier's deviation of the main carrier, roughly: a block sum of 112 natives of A cos at a mean pass of
    // ~0.48 (measured with a synthetic one), half of it in each of re / im's rotating pair; g's unit 22.4 MHz / 32768)
    s->dev_khz = dmau.fs_want > 0 ? dmau.lvl * dmau.lvl_k : dmau.lvl * 2.0f / (AU_D * 0.48f) * (22400.0f / 32768.0f);
    s->off_khz = (float)(dmau.fo / 1e3);
    s->blocks = dmau.blocks; s->resyncs = dmau.resyncs; s->samples = dmau.samples; s->clipped = dmau.clipped;
}
