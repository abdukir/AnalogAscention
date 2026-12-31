// SPDX-License-Identifier: GPL-3.0-or-later
// one decoder on two cores (included by aaf.c; aaf_set_split). A receiver with two slow cores (Artosyn AR9311:
// two Cortex-A53 at 800 MHz) has no core that does it alone. This thread keeps the reads' places, their phases and the slot
// rows (demod); a second one takes the rows from there: the slots in time order, the line tracker, luma, chroma, the lines'
// and the fields' callbacks (on that thread then). About half of the work each.
//
// The units go over in packs of B (a hand-over each unit would cost two wake-ups every 136 us). What each side reads of the
// other's state it reads as it was at a fixed place, never as it happens to be: the second stage gets the first's with
// each unit (bi), the first gets the second's as after the pack two before (fs). So the picture does not depend on the
// threads' timing: in turn on one thread (cpu -2) it is the same, bit for bit. Against unit_run the lock, the windows'
// top and the standard reach the first stage one to two packs later.
enum { SP_BMAX = 8, SP_KMAX = 8 };                     // (units a pack, packs under way: AAF_PACKS, 2 the default)
typedef struct { int16_t F[NGRP + 1][9][8] AL16; jump_t jmp[2 * PMAX + 4]; int nj, init, nxh, Ge, T1, shift, reset; int64_t pos0; sp_bi_t bi; } sp_unit_t;
typedef struct { int n; sp_unit_t u[SP_BMAX]; } sp_pack_t;
struct sp_s {
    sp_pack_t *pk[SP_KMAX]; sp_fs_t snap[2 * SP_KMAX]; int K;
    int B, threaded, cpu, run, T1b, shift, fresh; void (*hook)(int);
    uint64_t head, tail, waits, naps; volatile int64_t cpu_ns; int64_t cpu_seen; pthread_t th; pthread_mutex_t mu; pthread_cond_t cv_in, cv_out;
};
static void sp_snap(const aaf_t *d, sp_fs_t *s) {
    s->locked = d->locked; s->vlock = d->vlock; s->vprov = d->vprov; s->fast = d->fast; s->pal = d->pal; s->field_line = d->field_line;
    s->T1w = d->T1w; s->lt_flr = d->lt_flr; s->lt_ls = d->lt_ls; s->L = d->L;
}
static void sp_shift(aaf_t *d, int sh) { d->sp->shift += sh; }
#ifdef AAF_NEON
// Inside a line's picture, no jump near, the tracker not due: how many groups from g on are only slots, 64 pixels and 16
// colour cells each. That is most of them; sp_run makes them without looking at each again.
static inline int sp_plain(const aaf_t *d, int g, int jb) {
    if (!d->locked || !d->vlock || d->miss || d->au_on || !d->ln_on || !d->ln_emit || !d->ln_cuse || d->ref || d->ln_hr || !d->ln_n8ok || !d->ln_cok || !d->ln_crok) return 0;
    const int X = (d->ln_n8 + 512 + 7) >> 3, i1 = d->ln_ci1 + 16;
    if (X != d->ln_col || (unsigned)X > AAF_COLS - 64 || i1 != d->ln_cnext || i1 < 0 || i1 + 16 > NC) return 0;
    const int64_t room = (d->trk_at - (d->fb_n0 + d->fb_n) - 1) / 72;   // (the slot count stays below trk_at)
    int n = 30 - g, m = (jb - 9) / 8 - g + 1; if (m < n) n = m;
    m = (AAF_COLS - 64 - X) / 64 + 1; if (m < n) n = m;
    m = (NC - 16 - i1) / 16 + 1; if (m < n) n = m;
    return room < n ? (int)room : n;
}
HOT static void sp_run(aaf_t *d, const int16_t (*F)[9][8], int n) {
    const int64_t T = d->trk_at; int64_t tg = d->fb_n0 + d->fb_n; int16_t *fo = d->fb + d->fb_n;
    for (int i = 0; i < n; i++, tg += 72, fo += 72) if (tg + 72 > T - 190 || (tg + 72 > T - 712 && tg < T - 616)) rows_out_neon(F[i], fo);
    d->fb_n += 72 * n;
    const int n8 = d->ln_n8 + 512, X = (n8 + 7) >> 3; uint8_t *o = d->field[d->ln_row] + X;
    PM(9);
    for (int i = 0; i < n; i++) luma_k(d, F[i], F[i - 1], 8 * X - n8, o + 64 * i);
    d->ln_n8 = n8 + 512 * (n - 1); d->ln_col = X + 64 * n;
    PM(10);
    const int i1 = d->ln_ci1 + 16; int16_t *ou = d->cu[d->ln_cur] + CM + i1, *ov = d->cv[d->ln_cur] + CM + i1;
    if (d->ln_gw) chroma_run(d, F, n, ou, ov, d->ce[d->ln_cur] + CEO + (i1 >> 1)); else chroma_run(d, F, n, ou, ov, NULL);
    d->ln_ci1 = i1 + 16 * (n - 1); d->ln_cnext = d->ln_ci1 + 16;
}
#endif
// the second stage on one unit: unit_run from the slot rows on
HOT static void sp_back(aaf_t *d, sp_unit_t *k) {
    struct sp_s *sp = d->sp; const jump_t *jmp = k->jmp; const int nj = k->nj, nxh = k->nxh;
    d->bi = k->bi;
    if (k->init) {
        sp->T1b = k->T1; d->foffi = (int)lrint(0.336 * k->T1); d->foff = (float)d->foffi;
        const int64_t s0 = k->pos0 - OP; int64_t n = s0 / 168; if (s0 - 168 * n < 0) n--;
        d->fb_n = 0; d->fb_n0 = n; d->slip = (double)(s0 - 168 * n) / 168.0; d->sph = (uint32_t)(int64_t)llrint(d->slip * d->fsc_slot * 4294967296.0);
        d->aph = (uint32_t)(int64_t)llrint(d->slip * d->au_slot * 4294967296.0); d->au_have = 0;
        memset(d->sl, 0, sizeof d->sl); memset(d->hrow, 0, sizeof d->hrow); memset(d->uh, 0, sizeof d->uh); memset(d->vh, 0, sizeof d->vh);
        d->hol_hi = 0; memset(d->hol_hi4, 0, sizeof d->hol_hi4); d->locked = 0; d->ln_on = 0; d->ln_emit = d->ln_cuse = 0; d->hr_n = 0; d->trk_at = 0;
    } else {
        if (k->shift) slip_add(d, d->fb_n0 + d->fb_n, k->shift / 168.0);
        if (k->T1 != sp->T1b) {                                  // (retune: the windows' top moved, the slots kept follow it)
            const int old = d->foffi; d->acq.act = 0; sp->T1b = k->T1; d->foffi = (int)lrint(0.336 * k->T1); d->foff = (float)d->foffi;
            const int16_t dl = (int16_t)(d->foffi - old);
            for (int i = 0; i < d->fb_n; i++) d->fb[i] = (int16_t)(d->fb[i] + dl);
            for (int r = 0; r < 9; r++) for (int m = 0; m < 8; m++) d->hrow[0][r][m] = (int16_t)(d->hrow[0][r][m] + dl);
            if (d->ln_on) d->ln_black = sat16((int64_t)d->ln_black + dl);   // (a line being drawn: on two threads the move comes packs later, in the picture)
        }
    }
    memcpy(k->F[0], d->hrow[0], sizeof k->F[0]);
    fb_room(d, 2270 + nxh + 64);
    int ji = 0, jprev = 1;
    for (int g = 0; g < NGRP; g++) {
        const int b0 = g < 31 ? 8 * g : 244, lv = g < 31 ? 0 : 4;
        int16_t (*F)[8] = k->F[g + 1], (*Fp)[8] = k->F[g];
        while (ji < nj && jmp[ji].b <= b0) ji++;
        const int special = g == 31 || (ji < nj && jmp[ji].b <= b0 + 8);
#ifdef AAF_NEON
        if (!special && !jprev && g && g < 29 && !BI(wkv)) {
            const int n = sp_plain(d, g, ji < nj ? jmp[ji].b : 1 << 20);
            if (n >= 2) { sp_run(d, (const int16_t (*)[9][8])&k->F[g + 1], n); g += n - 1; continue; }
        }
#endif
        PM(4);
        int16_t *fo = d->fb + d->fb_n; const int64_t tg = d->fb_n0 + d->fb_n - 9 * lv;
        if (!g) for (int r = 0; r < 9; r++) { Fp[r][6] = d->fb_n >= 18 ? fo[r - 18] : 0; Fp[r][7] = d->fb_n >= 9 ? fo[r - 9] : 0; }
        if (!lv) {
            const int64_t T = d->trk_at;
            if (!d->locked || !d->vlock || d->miss || BI(wkv) || !g || g == 30 || special || jprev || tg + 72 > T - 190 || (tg + 72 > T - 712 && tg < T - 616)) {
#ifdef AAF_NEON
                if (!d->ref) rows_out_neon((const int16_t (*)[8])F, fo); else
#endif
                rows_out_c((const int16_t (*)[8])F, 0, fo);
            }
            d->fb_n += 72;
        } else {
            rows_out_c((const int16_t (*)[8])F, 4, fo); d->fb_n += 36;
            hole_note(d, nxh); hole_slots(d, nxh, F[8][7]);
        }
        const uint32_t aphg = d->aph; uint32_t dap = 0;
        jprev = special;
        const double Sg = d->slip; const uint32_t sphg = d->sph; int mj = 0, keep = !lv; uint32_t dph = 0;
        if (special) {
            for (int j = ji; j < nj && jmp[j].b <= b0 + 8; j++) {
                const int m = jmp[j].b - 1 - b0;
                if (m < lv) continue;
                const uint32_t s0 = d->sph, a0 = d->aph; slip_add(d, tg + 9 * (m + 1), 14.0 * jmp[j].c / 168.0);
                if (!mj) mj = m + 1;
                dph += d->sph - s0; dap += d->aph - a0; keep = 0;
            }
            if (d->au_on) { au_group(d, (const int16_t (*)[8])F, tg, aphg, lv, mj, dap); if (lv) au_slots(d, tg + 72, 2 + nxh, F[8][7], d->aph); }
            if (g == 31) slip_add(d, tg + 72 + 2 + nxh, (double)(k->Ge - 672 - 168 * nxh) / 168.0);
        } else if (d->au_on) au_group(d, (const int16_t (*)[8])F, tg, aphg, lv, 0, 0);
        if (d->fb_n0 + d->fb_n >= d->trk_at) { PM(8); trk_run(d); }
        if (d->ln_on) {
            if (d->ln_emit) {
                PM(9);
#ifdef AAF_NEON
                const int n8 = d->ln_n8 + 512, X = (n8 + 7) >> 3;
                if (!special && g && !d->ref && d->ln_n8ok && X == d->ln_col && (unsigned)X <= AAF_COLS - 64 && !d->ln_hr) {
                    luma_k(d, (const int16_t (*)[8])F, (const int16_t (*)[8])Fp, 8 * X - n8, d->field[d->ln_row] + X);
                    d->ln_n8 = n8; d->ln_col = X + 64;
                } else
#endif
                luma_group(d, (const int16_t (*)[8])F, (const int16_t (*)[8])Fp, (double)tg + Sg, lv, keep);
            }
            if (d->ln_cuse) {
                PM(10);
#ifdef AAF_NEON
                const int i1 = d->ln_ci1 + 16;
                if (!special && g && !d->ref && d->ln_cok && d->ln_crok && i1 == d->ln_cnext && i1 >= 0 && i1 + 16 <= NC) {
                    rstep_neon(d);
                    chroma_k(d, (const int16_t (*)[8])F, (const int16_t (*)[8])Fp, d->ln_cw1, d->cu[d->ln_cur] + CM + i1, d->cv[d->ln_cur] + CM + i1, d->ln_gw ? d->ce[d->ln_cur] + CEO + (i1 >> 1) : NULL);
                    d->ln_ci1 = i1; d->ln_cnext = i1 + 16;
                } else
#endif
                chroma_group(d, (const int16_t (*)[8])F, (const int16_t (*)[8])Fp, tg, Sg, sphg, lv, mj, dph, keep);
            }
        }
    }
    memcpy(d->hrow[0], k->F[NGRP], sizeof d->hrow[0]);
    if (d->au_qn) au_flush(d);
    PM(0);
}
static void sp_pack(aaf_t *d, uint64_t t) {
    sp_pack_t *p = d->sp->pk[t % (unsigned)d->sp->K];
    if (!d->sp->threaded) d->sp_in = 1;
    for (int i = 0; i < p->n; i++) sp_back(d, &p->u[i]);
    if (!d->sp->threaded) d->sp_in = 0;
    sp_snap(d, &d->sp->snap[t % (2 * SP_KMAX)]);
}
static void *sp_main(void *arg) {
    aaf_t *d = arg; struct sp_s *sp = d->sp; aaf_tl_back = 1; aaf_work_get();
    if (sp->cpu >= 0) { cpu_set_t cs; CPU_ZERO(&cs); CPU_SET(sp->cpu, &cs); pthread_setaffinity_np(pthread_self(), sizeof cs, &cs); }
    if (sp->hook) sp->hook(sp->cpu);
    pthread_mutex_lock(&sp->mu);
    for (;;) {
        while (sp->tail == sp->head && sp->run) { sp->naps++; pthread_cond_wait(&sp->cv_in, &sp->mu); }
        if (sp->tail == sp->head) break;
        const uint64_t t = sp->tail;
        pthread_mutex_unlock(&sp->mu);
        sp_pack(d, t);
        { struct timespec c; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c); __atomic_store_n(&sp->cpu_ns, (int64_t)c.tv_sec * 1000000000 + c.tv_nsec, __ATOMIC_RELAXED); }
        pthread_mutex_lock(&sp->mu);
        sp->tail = t + 1; pthread_cond_signal(&sp->cv_out);
    }
    pthread_mutex_unlock(&sp->mu);
    return NULL;
}
static void sp_push(aaf_t *d) {
    struct sp_s *sp = d->sp; const uint64_t h = sp->head;
    if (!sp->threaded) { sp_pack(d, h); sp->head = sp->tail = h + 1; }
    else { pthread_mutex_lock(&sp->mu); sp->head = h + 1; pthread_cond_signal(&sp->cv_in); pthread_mutex_unlock(&sp->mu); }
}
static void sp_until(struct sp_s *sp, uint64_t t) {              // (until the second stage has done t packs)
    if (!sp->threaded) return;
    pthread_mutex_lock(&sp->mu);
    while (sp->tail < t) { sp->waits++; pthread_cond_wait(&sp->cv_out, &sp->mu); }
    pthread_mutex_unlock(&sp->mu);
}
// Everything handed over and done; then the first stage may touch the second's state, up to the next frame.
static void sp_sync(aaf_t *d) {
    struct sp_s *sp = d->sp;
    if (!sp || aaf_tl_back || d->sp_in) return;                  // (d->sp_in: called from a callback, in turn)
    if (!sp->fresh) { sp_pack_t *p = sp->pk[sp->head % (unsigned)sp->K]; if (p->n) { sp_push(d); sp_until(sp, sp->head); sp->pk[sp->head % (unsigned)sp->K]->n = 0; } else sp_until(sp, sp->head); }
    sp->fresh = 1;
}
static void sp_begin(aaf_t *d) {                                 // (a frame: after a sync the second stage's state as it is now)
    struct sp_s *sp = d->sp; if (!sp->fresh) return;
    sp_snap(d, &d->fs); for (int i = 0; i < 2 * SP_KMAX; i++) sp->snap[i] = d->fs;
    sp->pk[sp->head % (unsigned)sp->K]->n = 0; sp->fresh = 0;
}
static void hole_scan(aaf_t *d, const uint8_t *raw, int ant, int64_t pos0);
// the first stage on one unit: unit_run up to the slot rows
HOT static void sp_unit(aaf_t *d, const uint8_t *raw, const uint8_t *rawn, int ant, int antn, int64_t pos0, int64_t pos0n, const jump_t *jmp, int nj) {
    struct sp_s *sp = d->sp; if (sp->fresh) sp_begin(d);
    sp_pack_t *pk = sp->pk[sp->head % (unsigned)sp->K]; sp_unit_t *k = &pk->u[pk->n];
    const int dl0 = (int)(pos0 % 125), dln = (int)(pos0n % 125); int sumc = 0;
    for (int i = 0; i < nj; i++) sumc += jmp[i].c;
    PM(3);
    k->init = !d->dm_init; k->pos0 = pos0; k->nj = nj; memcpy(k->jmp, jmp, (size_t)nj * sizeof *jmp);
    if (d->T1 != d->fs.T1w) { d->T1 = d->fs.T1w; for (int n = 0; n < 133; n++) d->tkg[n] = (int16_t)(uint16_t)(G_kg[n] * d->T1); }
    k->T1 = d->T1;
    if (k->init) { memset(d->e8c, 0, sizeof d->e8c); d->dm_init = 1; sp->shift = 0; }
    k->shift = sp->shift; sp->shift = 0;
    const int64_t Gu = pos0n - (pos0 + 168 * (int64_t)(U - 1 + NBUR - 1) + 14 * (int64_t)sumc);
    const int reset = Gu > GAP_OK(d->fs.locked, d->fs.vlock && !d->fs.vprov) || Gu < (d->seam ? 300 : 336), Ge = reset ? 672 - 168 * d->seam : (int)Gu, nxh = d->seam ? (Ge - 336 + 84) / 168 - 2 : Ge > 672 + 84 ? (Ge - 672 + 84) / 168 : 0;
    k->Ge = Ge; k->nxh = nxh;
    if (!d->ph_done && !d->pn_ok) phases_k(d, raw, 0, d->P2[0], ant);
    int ji = 0, dg = dl0, amp = 0;
    wk_eval(d);
    for (int g = 0; g < 32; g += 4) { const int I = (int8_t)raw[128 * g], Q = (int8_t)raw[128 * g + 1]; amp += I * I + Q * Q; }
#ifdef AAF_NEON
    const int plain = !nj && !d->ref && !d->ph_done;
#endif
    for (int g = 0; g < NGRP; g++) {
        const int b0 = g < 31 ? 8 * g : 244;
        int16_t (*F)[8] = k->F[g + 1];
#ifdef AAF_NEON
        if (plain && g && g < 30) {                              // (most groups: no jump in the unit, the next group in the same one)
            const int16_t (*const P)[8] = (const int16_t (*)[8])d->P2[g & 1]; int16_t (*const Pn)[8] = d->P2[(g + 1) & 1];
            PM(1);
            phases_k(d, raw, g + 1, Pn, ant);
            PM(3);
            int dnx = dg + 96; dnx -= 125 & -(dnx >= 125);
            const int a0n = st_a((const int16_t (*)[8])Pn, 0, 0, d->T1, dnx);
            demod_neon(d, P, NofD[dg], Pn[0][0], a0n, d->e8c, F); dg = dnx;
            continue;
        }
#endif
        const int16_t (*P)[8] = (const int16_t (*)[8])(d->ph_done ? d->PBf[g] : d->P2[g & 1]), (*Pn)[8] = (const int16_t (*)[8])(d->ph_done && g < 31 ? d->PBf[g + 1] : d->P2[(g + 1) & 1]);
        PM(1);
        if (g == 31) { phases_k(d, rawn, 0, d->P2[0], antn); d->pn_ok = 1; } else if (!d->ph_done) phases_k(d, raw, g + 1, d->P2[(g + 1) & 1], ant);
        PM(3);
        while (ji < nj && jmp[ji].b <= b0) ji++;
        const int jin = ji < nj && jmp[ji].b <= b0 + 7, special = g == 31 || (ji < nj && jmp[ji].b <= b0 + 8);
        int p0n, a0n, dn, dnx = dg + 96; dnx -= 125 & -(dnx >= 125);
        if (g < 30) { p0n = Pn[0][0]; dn = nj ? d0_at(dl0, jmp, nj, b0 + 8) : dnx; a0n = st_a(Pn, 0, 0, d->T1, dn); }
        else if (g == 30) { p0n = Pn[0][4]; dn = nj ? d0_at(dl0, jmp, nj, 248) : dnx; a0n = st_a(Pn, 4, 0, d->T1, dn); }
        else { p0n = Pn[0][0]; dn = dln; a0n = st_a(Pn, 0, 0, d->T1, dn); }
        (void)jin;
#ifdef AAF_NEON
        if (!jin && !d->ref) demod_neon(d, P, NofD[nj ? d0_at(dl0, jmp, nj, b0) : dg], p0n, a0n, d->e8c, F); else
#endif
        { uint8_t nx[8]; for (int m = 0; m < 8; m++) nx[m] = NofD[d0_at(dl0, jmp, nj, b0 + m)]; demod_c(d, P, nx, p0n, a0n, d->e8c, F); }
        if (g < 30) dg = dnx; else { dg += 48; dg -= 125 & -(dg >= 125); }
        if (special) {
            PM(6);
            for (int j = ji; j < nj && jmp[j].b <= b0 + 8; j++) {
                const int m = jmp[j].b - 1 - b0; int pn = p0n; int an = a0n;
                if (m < 7) { pn = P[0][m + 1]; an = st_a(P, m + 1, 0, d->T1, d0_at(dl0, jmp, nj, b0 + m + 1)); }
                demod_fix(d, P, m, d0_at(dl0, jmp, nj, b0 + m), 336 + 14 * jmp[j].c, 0, pn, an, d->e8c, F);
            }
            if (g == 31 && d->seam) { if (Ge != 336 || ant != antn) demod_fix(d, P, 7, d0_at(dl0, jmp, nj, 251), Ge, ant != antn, p0n, a0n, d->e8c, F); }
            else if (g == 31) demod_fix(d, P, 7, d0_at(dl0, jmp, nj, 251), Ge, 1, p0n, a0n, d->e8c, F);
        }
    }
    {
        const double am = sqrt(amp / 8.0);
        if (ant) { d->st.amp_b += 0.05 * (am - d->st.amp_b); d->st.units_b++; } else d->st.amp_a += 0.05 * (am - d->st.amp_a);
        d->st.share_b += 0.02 * ((double)ant - d->st.share_b);
    }
    d->ph_done = 0;
    if (reset) d->dm_init = 0;
    sp_bi_t *b = &k->bi;
    memcpy(b->rip, d->rip, sizeof b->rip); memcpy(b->envm, d->envm, sizeof b->envm); b->rip_ok[0] = d->rip_ok[0]; b->rip_ok[1] = d->rip_ok[1]; b->share_b = d->st.share_b;
    b->wkv = d->wkv; b->wk_want = d->wk_want; b->nr_wk = d->nr_wk; b->cg_wkf = d->cg_wkf; b->wn_on = d->wn_on;
    b->fd_on = d->fd_on; b->fd_us = d->fd_us; b->fd_t0 = d->fd_t0; b->fd_s0 = d->fd_s0; b->fd_s1 = d->fd_s1; b->fd_q0 = d->fd_q0; b->fd_q1 = d->fd_q1;
    b->wf_s0 = d->wf_s0; b->wf_s1 = d->wf_s1; b->wf_q0 = d->wf_q0; b->wf_q1 = d->wf_q1;
    b->anc_ok = d->anc_ok; b->anc_mc = d->anc_mc; b->anc_m32 = d->anc_m32; b->anc_bin = d->anc_bin;
    PM(0);
    if (++pk->n < sp->B) return;
    sp_push(d);
    sp_until(sp, sp->head >= (unsigned)sp->K ? sp->head - (unsigned)sp->K + 1 : 0);                                  // (the pack before the one just handed over: its memory is filled next)
    if (sp->head >= (unsigned)sp->K) d->fs = sp->snap[(sp->head - (unsigned)sp->K) % (2 * SP_KMAX)];
    sp->pk[sp->head % (unsigned)sp->K]->n = 0;
}
int aaf_set_split(aaf_t *d, int packs, int cpu, void (*start)(int cpu)) {
    struct sp_s *sp = d->sp;
    if (sp) {
        sp_sync(d);
        if (sp->threaded) { pthread_mutex_lock(&sp->mu); sp->run = 0; pthread_cond_signal(&sp->cv_in); pthread_mutex_unlock(&sp->mu); pthread_join(sp->th, NULL); }
        pthread_mutex_destroy(&sp->mu); pthread_cond_destroy(&sp->cv_in); pthread_cond_destroy(&sp->cv_out);
        for (int i = 0; i < SP_KMAX; i++) free(sp->pk[i]);
        free(sp); d->sp = NULL; d->dm_init = 0; d->T1 = d->T1w; t1_tables(d); d->hcur = 0;
    }
    if (packs <= 0) return 0;
    if (!(sp = calloc(1, sizeof *sp))) return -1;
    sp->B = packs > SP_BMAX ? SP_BMAX : packs; sp->cpu = cpu; sp->threaded = cpu >= -1; sp->run = 1; sp->fresh = 1; sp->hook = start; sp->T1b = d->T1;
    pthread_mutex_init(&sp->mu, NULL); pthread_cond_init(&sp->cv_in, NULL); pthread_cond_init(&sp->cv_out, NULL);
    const size_t sz = (offsetof(sp_pack_t, u) + (size_t)sp->B * sizeof(sp_unit_t) + 63) & ~(size_t)63;
    sp->K = getenv("AAF_PACKS") ? atoi(getenv("AAF_PACKS")) : 2; if (sp->K < 2) sp->K = 2; if (sp->K > SP_KMAX) sp->K = SP_KMAX;
    int bad = 0;
    for (int i = 0; i < sp->K; i++) { if ((sp->pk[i] = aligned_alloc(64, sz))) memset(sp->pk[i], 0, sz); else bad = 1; }
    d->sp = sp; d->dm_init = 0;
    if (bad || (sp->threaded && (aaf_work_reserve(1) || pthread_create(&sp->th, NULL, sp_main, d)))) {
        for (int i = 0; i < SP_KMAX; i++) free(sp->pk[i]);
        pthread_mutex_destroy(&sp->mu); pthread_cond_destroy(&sp->cv_in); pthread_cond_destroy(&sp->cv_out); free(sp); d->sp = NULL; return -1;
    }
    return 0;
}
int64_t aaf_split_cpu_ns(const aaf_t *d) { return d->sp ? __atomic_load_n(&d->sp->cpu_ns, __ATOMIC_RELAXED) : 0; }
int aaf_pal_now(const aaf_t *d) { return d->sp ? d->fs.pal : d->pal; }
int aaf_picture_now(const aaf_t *d) { const int l = d->sp ? d->fs.locked : d->locked, v = d->sp ? d->fs.vlock && !d->fs.vprov : d->vlock && !d->vprov; return l ? v ? 2 : 1 : 0; }
double aaf_split_cpu_us(aaf_t *d) { struct sp_s *sp = d->sp; if (!sp) return 0; const int64_t n = __atomic_load_n(&sp->cpu_ns, __ATOMIC_RELAXED), r = n - sp->cpu_seen; sp->cpu_seen = n; return (double)r * 1e-3; }
void aaf_split_sync(aaf_t *d) { if (d) sp_sync(d); }
void aaf_split_stats(const aaf_t *d, uint64_t *packs, uint64_t *waits, uint64_t *naps) { const struct sp_s *sp = d->sp; *packs = sp ? sp->tail : 0; *waits = sp ? sp->waits : 0; *naps = sp ? sp->naps : 0; }
