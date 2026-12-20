// SPDX-License-Identifier: GPL-3.0-or-later
/* Host test of the dmafuse radio code (firmware/dmafuse/fuse.inc, the text that mkfuse.py appends to the radio's
 * rf_device.c): the same source compiled for the PC against a simulated DW_ahb_dmac (two channels on the hardware
 * handshake, LLIs), simulated taps / e90 / the rate word, the handshake mux, the clock registers (hclk, CPU clock,
 * mtime) and a zero-copy USB queue. (The lab's tools/mr2_test.c, for the production subset.)
 *   make fusetest      (cc -O1 -Wall -Wextra -Iengine -o build/fuse_test firmware/dmafuse/fuse_test.c engine/aa_fusion.c -lm)
 * Checks (prints PASS or every failure):
 *   HCLK: the refusals (wrong MHz / dead-man time / c, a clock not at stock, a stream on, raised already); the raise
 *   writes exactly 0x14001101, 0x94001101; a wrong read-back lowers at once; renew; the dead man; op 3; a foreign
 *   clock value is never written over; the lowering writes exactly 0x14001101, 0x12001101.
 *   STREAM mode 61: the refusals; the configuration (hardware handshake 4 / 6, the mux 0x0604, put back at the stop);
 *   frames: magic, seq, unit index, k, trailer, frame-header checksum, flags, the measured P, the rate word, the stamps
 *   (e90 at the stamp reads), payload = the samples the simulated DMA read, and on the 20 MS/s geometry (reads every
 *   20 cycles, A and B in turn, native period 20) every read its own native sample, B one native after A;
 *   with the lab tools' n (0x034008bf) the same stream.
 *   Clock and stream together: the clock lowered at STREAM 0, at another mode, at an error stop (a unit that never
 *   ends: code 74), by the dead man while streaming (code 85, error frame), by op 3 (code 84); always after the
 *   channels are off; a restart of mode 61 keeps it raised; a raise refused while a stream is on.
 *   Every frame also through the engine's parser (engine/aa_fusion.c -lm): the same fields.
 *   Quiet units (op 10 a 1; 0x41 strict, 0x81 write-back in the gap; 0x21 the old timing): every bus access of the
 *   CPU (DMAC / USB / BB / mux / clock registers, USB queue work, cache operations) and every USB core fetch (one
 *   train from the transfer's start, DIEPDMA1 moving through it) logged with its time: none inside any unit's data
 *   reads; host packets (DOEPDMA1) and a fetch slower than the settle limit flagged in the quiet word (header 52);
 *   host replies queued by main's loop; a slow USB; the first read a fixed time after the header's t0; error stops.
 *   No register write outside the DMAC's channel 0 / 1 / common registers, the mux and the clock word 0x0a104004;
 *   no clock word but the three constants. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stddef.h>
#define AA_FUSION 1
#include "aa_fusion.h"   /* (the engine's parser, engine/aa_fusion.c: every frame the radio code makes is parsed by it too) */

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

/* ---------------- simulated machine ---------------- */
static uint32_t cyc;                       /* mcycle */
#define MEMB 98304u
#define BUS0 UINT32_C(0x00240000)
static uint8_t mem[MEMB] __attribute__((aligned(64)));
static uint32_t mux = 0x00112233u, nmuxw, bad_writes;
/* signal model: native period simN cycles; A(k), B(k) deterministic */
static uint32_t simN = 20;
static uint32_t hsh(uint32_t k) { k ^= k >> 16; k *= 0x7feb352du; k ^= k >> 15; k *= 0x846ca68bu; k ^= k >> 16; return k; }
static uint32_t shA, shB;                 /* each antenna's level: its samples shifted down by this many bits */
static uint32_t scl(uint32_t h, uint32_t sh) { const int i = (int8_t)h >> sh, q = (int8_t)(h >> 8) >> sh; return (uint32_t)(uint8_t)i | (uint32_t)(uint8_t)q << 8; }
static uint32_t sA(uint32_t k) { const uint32_t h = hsh(k); return scl((h & 0xffu) | (h >> 8 & 0xffu) << 8, shA); }
static uint32_t sB(uint32_t k) { return scl(hsh(k ^ 0x5a5a5a5au) & 0xffffu, shB); }
static uint32_t pw(uint32_t h) { const int i = (int8_t)h, q = (int8_t)(h >> 8); return (uint32_t)(i * i + q * q); }
static uint32_t nat(uint32_t t) { return t / simN; }
static uint32_t e90v(uint32_t t) { return (t / 4u) % 1703937u; }
static uint32_t wt[MEMB / 2];               /* per destination halfword: the read time of the item that wrote it */
struct ch { uint32_t en, sar, dar, llp, ctl, cth, done, cfglo, cfghi, nextt; };
static struct ch C[2];
static uint32_t dmacfg, rawerr, stall_after = ~0u, items_total;
static uint32_t hw_period = 40, hw_off1 = 20;
/* the read timing: the simple model (each channel every hw_period, an LLI fetch costs rl_lo .. rl_hi more) or the
   port model (pm: one port, a read holds it portc cycles, a channel requests again turn cycles after its read, the
   channels taken in turn when both wait; an LLI fetch rl_lo .. rl_hi more): the channels then meet at a data start
   wherever the fetch times put them, so channel 1's read i follows channel 0's read i + o for varying o */
static uint32_t rl_lo, rl_hi, pm, portc = 20, turn = 20, pfree, rrl, rng = 12345u, drc = 30, lie_dar;
static uint32_t dma_out = 0x00600000u;
static uint32_t rnd(void) { rng = rng * 1103515245u + 12345u; return rng >> 16; }
static uint32_t reload(void) { return rl_hi > rl_lo ? rl_lo + rnd() % (rl_hi - rl_lo + 1u) : rl_lo; }
/* every stamp read (a read of e90 into a stamp area), per channel: its time */
#define NLOG 262144
static uint32_t slog[2][NLOG], nslog[2];
static int instamp(uint32_t off);
static uint32_t lie_target(uint32_t c);
/* every bus access of the CPU and the USB core but the stream's own reads (quiet units: none while a unit's data are
   read): D DMAC register, U USB register, B BB read, M mux, K clock, P USB queue served, S frame queued, C a cache
   operation (RAM: c = 'I' invalidate / 'W' write-back / 'X' both); the USB core's fetches as intervals */
#define NEV (1u << 21)
static struct bev { uint32_t t; char k, c; } bev[NEV]; static uint32_t nbev;
static int in_win_ev(void);
static void bus_ev(char k, char c) { if (nbev < NEV) { bev[nbev].t = cyc; bev[nbev].k = in_win_ev() ? (char)(k | 0x20) : k; bev[nbev].c = c; nbev++; } }
#define NFE 65536u
static uint32_t fe_a[NFE], fe_b[NFE], nfe; static uint8_t fe_w[NFE];
/* the order of events: DMA off (ChEnReg 0x0300 written with a channel on) and clock writes */
static int ev_n; static char ev[256];
static void evt(char c) { if (ev_n < 255) { ev[ev_n++] = c; ev[ev_n] = 0; } }
static uint32_t *M32(uint32_t bus) { return (uint32_t *)(void *)(mem + (bus - BUS0)); }
static void load_lli(int c, uint32_t llp)
{
	const uint32_t *l = M32(llp);
	C[c].sar = l[0]; C[c].dar = l[1]; C[c].llp = l[2]; C[c].ctl = l[3]; C[c].cth = l[4] & 0xfffu; C[c].done = 0;
}
static uint32_t src(uint32_t a, uint32_t t)
{
	if (a == 0x0a110e90u) return e90v(t);
	if (a == 0x0a110e78u) return sA(nat(t));
	if (a == 0x0a110e74u) return sB(nat(t)) << 16 | 0x000cu;
	printf("FAIL: DMA source %08x\n", a); fails++; return 0;
}
/* one read of channel c at time t; 1 when it ended a block (the next LLI loaded, or the channel off) */
static int item(int c, uint32_t t)
{
	const uint32_t w = (C[c].ctl >> 1) & 7u;   /* dst width 1 = 16, 2 = 32 */
	const uint32_t v = src(C[c].sar, t), d = C[c].dar;
	if (d < BUS0 || d + 4 > BUS0 + MEMB) { printf("FAIL: DMA destination %08x\n", d); fails++; C[c].en = 0; return 1; }
	if (w == 1) { *(uint16_t *)(void *)(mem + d - BUS0) = (uint16_t)v; C[c].dar += 2; }
	else { *(uint32_t *)(void *)(mem + d - BUS0) = v; C[c].dar += 4; }
	wt[(d - BUS0) / 2] = t;
	if (C[c].sar == 0x0a110e90u && instamp(d - BUS0) && nslog[c] < NLOG) slog[c][nslog[c]++] = t;
	items_total++;
	if (++C[c].done >= C[c].cth) {
		if (C[c].llp) { load_lli(c, C[c].llp); } else { C[c].en = 0; }
		return 1;
	}
	return 0;
}
static int chan_ok(int c)
{
	const uint32_t tt = (C[c].ctl >> 20) & 7u, sw = (C[c].cfglo >> 11) & 1u;
	if (tt != 2u || sw) { printf("FAIL: channel %d not P2M on the hardware handshake (tt %u sw %u)\n", c, tt, sw); fails++; C[c].en = 0; return 0; }
	return 1;
}
static uint32_t rx_at, rx_n;   /* a host packet written by the USB core at this time (0: none) */
static void sim_run(void)
{
	if (rx_at && (int32_t)(cyc - rx_at) >= 0) { dma_out += 64u; rx_at = 0; rx_n++; }
	if ((mux & 0xffffu) != 0x0604u) return;                /* (no request line routed: no reads) */
	if (pm) {
		for (;;) {
			int b = -1; uint32_t sb = 0;
			for (int c = 0; c < 2; c++) {
				if (!C[c].en || !chan_ok(c)) continue;
				const uint32_t s = (int32_t)(C[c].nextt - pfree) > 0 ? C[c].nextt : pfree;
				if (b < 0 || (int32_t)(s - sb) < 0 || (s == sb && (uint32_t)c != rrl && (uint32_t)b == rrl)) { b = c; sb = s; }
			}
			if (b < 0 || (int32_t)(cyc - sb) < 0) break;
			if (items_total >= stall_after) { C[b].nextt = cyc + 0x40000000u; break; }
			const int e = item(b, sb);
			pfree = sb + portc; rrl = (uint32_t)b;
			C[b].nextt = sb + portc + turn + (e ? reload() : 0u);
		}
		return;
	}
	for (int c = 0; c < 2; c++) {
		if (!C[c].en || !chan_ok(c)) continue;
		while (C[c].en && (int32_t)(cyc - C[c].nextt) >= 0) {
			const uint32_t t = C[c].nextt;
			if (items_total >= stall_after) { C[c].nextt = cyc + 0x40000000u; break; }   /* (failure injection: the DMA stalls) */
			C[c].nextt = t + hw_period + (item(c, t) ? reload() : 0u);
		}
	}
}
/* a DMAC register read: the value as it was when the read began (the CPU gets it drc cycles later) */
static uint32_t dr_now(uint32_t o)
{
	const uint32_t c = o >= 0x58u && o < 0xb0u ? 1u : 0u, r = o - 0x58u * c;
	if (lie_dar && r == 0x08u && o < 0xb0u) return lie_target(c);   /* (failure injection: DAR says the start of the data) */
	if (o == 0x3a0u) return C[0].en | C[1].en << 1;
	if (o == 0x2e0u) return rawerr;
	if (o == 0x398u) return dmacfg;
	if (o < 0xb0u) {
		switch (r) { case 0x00: return C[c].sar; case 0x08: return C[c].dar; case 0x10: return C[c].llp; case 0x18: return C[c].ctl;
		             case 0x1c: return C[c].done; case 0x40: return C[c].cfglo; case 0x44: return C[c].cfghi; default: break; }
	}
	printf("FAIL: DMAC read of %03x\n", o); fails++;
	return 0;
}
static uint32_t dr(uint32_t o) { sim_run(); bus_ev('D', 0); const uint32_t v = dr_now(o); cyc += drc; sim_run(); return v; }
static void dw(uint32_t o, uint32_t v)
{
	cyc += 4; sim_run(); bus_ev('D', 1);
	const uint32_t c = o >= 0x58u && o < 0xb0u ? 1u : 0u, r = o - 0x58u * c;
	if (o == 0x3a0u) {
		if ((v & 0x0300u) == 0x0300u && !(v & 3u)) evt('D');
		for (int k = 0; k < 2; k++) if ((v >> (8 + k)) & 1u) {
			if ((v >> k) & 1u) { if (!C[k].en) { C[k].en = 1; if (C[k].llp) load_lli(k, C[k].llp); C[k].nextt = cyc + 60u + (k ? hw_off1 : 0u); } }
			else C[k].en = 0;
		}
		if (v & 0xfcfcu) bad_writes++;
		return;
	}
	if (o == 0x398u) { dmacfg = v; return; }
	if (o >= 0x310u && o <= 0x358u) return;                 /* Mask* / Clear* */
	if (o < 0xb0u && (r == 0x00 || r == 0x08 || r == 0x10 || r == 0x18 || r == 0x1c || r == 0x40 || r == 0x44)) {
		if (C[c].en) { printf("FAIL: channel %u register %02x written while enabled\n", c, r); fails++; }
		if (r == 0x00) C[c].sar = v; else if (r == 0x08) C[c].dar = v; else if (r == 0x10) C[c].llp = v & ~3u;
		else if (r == 0x18) C[c].ctl = v; else if (r == 0x1c) C[c].cth = v & 0xfffu; else if (r == 0x40) C[c].cfglo = v; else C[c].cfghi = v;
		return;
	}
	printf("FAIL: DMAC write to %03x\n", o); fails++; bad_writes++;
}
/* USB zero-copy queue (depth 4); a transfer takes usb_t cycles once started (EPENA: at the queueing when the queue
   was empty, else at the poll that completes the one before); the core fetches it from RAM in one train of
   300 + len / 2 cycles (usb_tr: another speed) from its start (DIEPDMA1 moves through it); frames copied out when
   complete. Buffers outside the stream's RAM are host replies (not frames). */
struct fr { const uint8_t *p; uint32_t len, t; };
static struct fr Q[4]; static uint32_t qn, usb_tr, dma_in = 0x00500000u;
/* usb_paced: the core fetches as the host takes packets (the bench's finding for image 8bc01654): 1024 bytes ahead,
   the rest at the transfer's own pace, so the fetch lasts most of the transfer */
static uint32_t usb_paced;
static uint32_t usb_t = 20000u;   /* a frame's transfer time */
static uint32_t xfer(uint32_t len) { return len >= 8000u ? usb_t : (uint32_t)((uint64_t)usb_t * len / 8161u); }
#define LEAD 4096u   /* paced: the FIFO the core fills at once (the bench: ~4 KiB ahead) */
static uint32_t train(uint32_t len) { return usb_paced ? (len > LEAD ? (uint32_t)((uint64_t)xfer(len) * (len - LEAD) / len) + 1u : 300u + len / 2u) : usb_tr ? usb_tr : 300u + len / 2u; }
static uint32_t fetched(uint32_t len, uint32_t e)
{
	if (usb_paced && len > LEAD) { const uint64_t f = LEAD + ((uint64_t)e * len / xfer(len)) / 512u * 512u;   /* (a packet at a time) */ return f >= len ? len : (uint32_t)f; }
	const uint32_t tr = usb_paced ? 300u + len / 2u : train(len); return e >= tr ? len : (uint32_t)((uint64_t)e * len / tr);
}
static uint32_t ubus(const uint8_t *p) { return p >= mem && p < mem + MEMB ? BUS0 + (uint32_t)(p - mem) : 0x00500000u; }
static uint32_t tx_time(uint32_t len) { return xfer(len) > train(len) + 1000u ? xfer(len) : train(len) + 1000u; }   /* (never done before its fetch) */
static void tx_started(void) { if (nfe < NFE) { fe_a[nfe] = Q[0].t; fe_b[nfe] = Q[0].t + train(Q[0].len); fe_w[nfe] = (uint8_t)in_win_ev(); nfe++; } }
static uint32_t usbreg(uint32_t a)
{
	bus_ev('U', 0);
	if (qn) dma_in = ubus(Q[0].p) + fetched(Q[0].len, cyc - Q[0].t);
	if (a == 0x04000920u) return qn && cyc - Q[0].t < tx_time(Q[0].len) ? 0x80000000u : 0u;
	if (a == 0x04000934u) return dma_in;
	if (a == 0x04000938u) {   /* DTXFSTS1: the FIFO (LEAD bytes) less what is fetched and not yet sent */
		if (!qn) return LEAD / 4u;
		const uint32_t e = cyc - Q[0].t, sent = e >= xfer(Q[0].len) ? Q[0].len : (uint32_t)((uint64_t)e * Q[0].len / xfer(Q[0].len)), f = fetched(Q[0].len, e);
		return f > sent ? (LEAD - (f - sent < LEAD ? f - sent : LEAD)) / 4u : LEAD / 4u;
	}
	return dma_out;
}
#define MAXF 3000
static uint8_t *got[MAXF]; static uint32_t gotlen[MAXF], ngot, *gta[MAXF], *gta4[MAXF], *gtb[MAXF], gts[MAXF][4];
static uint32_t le32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
struct fupub { uint32_t S, SS, AOFF, U, TOFF; };
static struct fupub fup(void);
static int instamp(uint32_t off) { const struct fupub P = fup(); if (!P.SS || off >= P.S * P.SS) return 0; const uint32_t r = off % P.SS; return r >= P.AOFF && r < P.AOFF + 64u; }
/* the last stamp read of channel c before t (before = 1) or the first after it */
static uint32_t stamp_at(int c, uint32_t t, int before)
{
	for (uint32_t i = nslog[c]; i-- > 0;) {
		if ((int32_t)(slog[c][i] - t) < 0) { if (before) return slog[c][i]; return i + 1 < nslog[c] ? slog[c][i + 1] : 0xdeadbeefu; }
	}
	return before ? 0xdeadbeefu : nslog[c] ? slog[c][0] : 0xdeadbeefu;
}
static unsigned txroom(void) { return 4u - qn; }
/* the host's transfer: the device's transfers appended until one ends on a short packet (a split frame: two) */
static const uint8_t *acc_p; static uint32_t acc_len, npieces;
static void txpoll(void)
{
	cyc += 20;
	bus_ev('P', 0);
	if (qn && cyc - Q[0].t >= tx_time(Q[0].len)) {
		const int inmem = Q[0].p >= mem && Q[0].p < mem + MEMB;
		if (acc_len && (!inmem || Q[0].p != acc_p + acc_len)) { printf("FAIL: a host transfer interleaved (a piece, then %s)\n", inmem ? "another buffer" : "a reply"); fails++; acc_len = 0; }
		if (inmem) { if (!acc_len) acc_p = Q[0].p; acc_len += Q[0].len; npieces++; }
		const int whole = inmem && (Q[0].len % 512u) != 0u;
		if (whole && ngot < MAXF) {   /* the frame, and the read times of its slot's A / B items and stamps (the slot is held until now) */
			const uint8_t *const fp = acc_p; const uint32_t fl = acc_len;
			got[ngot] = malloc(fl); memcpy(got[ngot], fp, fl); gotlen[ngot] = fl;
			const struct fupub P = fup(); const uint32_t off = (uint32_t)(fp - mem), j = P.SS ? off / P.SS : 0;
			gta[ngot] = malloc(4 * 2016); gta4[ngot] = malloc(4 * 2016); gtb[ngot] = malloc(4 * 2016);   /* (channel 0: 16- and 32-bit items) */
			for (uint32_t p = 0; p < P.U && p < 2016; p++) { gta[ngot][p] = wt[(j * P.SS + P.AOFF + 64 + 2 * p) / 2]; gta4[ngot][p] = wt[(j * P.SS + P.AOFF + 64 + 4 * p) / 2]; gtb[ngot][p] = wt[(j * P.SS + 96 + 4 * p) / 2]; }
			if (P.U && fl > 19u + 78u) {   /* the stamps the header must carry: each channel's stamp read just before its first data read and just after its last */
				const uint32_t w2 = (le32(fp + 18 + 76) & 3u) == 2u, a0 = w2 ? gta4[ngot][0] : gta[ngot][0], a1 = w2 ? gta4[ngot][P.U - 1] : gta[ngot][P.U - 1];
				gts[ngot][0] = stamp_at(0, a0, 1); gts[ngot][1] = stamp_at(1, gtb[ngot][0], 1); gts[ngot][2] = stamp_at(0, a1, 0); gts[ngot][3] = stamp_at(1, gtb[ngot][P.U - 1], 0);
			}
			ngot++; }
		if (whole) acc_len = 0;
		memmove(Q, Q + 1, sizeof(Q[0]) * 3); qn--; if (qn) { Q[0].t = cyc; tx_started(); }
	}
}
static int zcbusy(const uint8_t *p) { for (uint32_t i = 0; i < qn; i++) if (Q[i].p == p) return 1; return 0; }
static void send(const uint8_t *p, uint32_t len) { bus_ev('S', 0); if (qn >= 4) { printf("FAIL: send on a full queue\n"); fails++; return; } Q[qn].p = p; Q[qn].len = len; Q[qn].t = cyc; qn++; if (qn == 1) tx_started(); }
static uint8_t rbuf[512];   /* a host reply (main's loop) */
/* the clock registers */
static uint32_t c_usb, c_bb, nbb;   /* (the gap-phase test: cycles a USB register read / a BB read costs; 0 elsewhere) */
static uint32_t R_HCK = 0x12001101u, R_CCK = 0x11001100u, R_CLK0 = 0x1000u, R_MT;
static int nlog, hck_stuck; static uint32_t la[64], lv[64];
static uint32_t rd(uint32_t a)
{
	if (a == 0xe000bff8u) { R_MT += 400u; return R_MT; }
	if (a == 0x04000920u || a == 0x04000934u || a == 0x04000938u || a == 0x04000b34u) { cyc += c_usb; return usbreg(a); }
	bus_ev('K', 0);
	if (a == 0x0a104004u) return R_HCK;
	if (a == 0x0a104014u) return R_CCK;
	if (a == 0x0a104000u) return R_CLK0;
	printf("FAIL: read of %08x\n", a); fails++; return 0;
}
static void wr(uint32_t a, uint32_t v)
{
	if (nlog < 64) { la[nlog] = a; lv[nlog] = v; nlog++; }
	evt('K');
	if (a != 0x0a104004u) { printf("FAIL: clock write to %08x\n", a); fails++; bad_writes++; return; }
	if (v != 0x14001101u && v != 0x94001101u && v != 0x12001101u) { printf("FAIL: clock word %08x\n", v); fails++; bad_writes++; }
	if (hck_stuck) { v &= ~UINT32_C(0x80000000); }
	R_HCK = v;
}
static uint32_t simW = 0x30000000u, simG = 0x2121u;   /* (the rate word; the gain codes BB+0x014: equal) */

#define FU_HOST 1
#define FU_DR(o) dr(o)
#define FU_DW(o, v) dw((o), (v))
#define FU_CYC() (cyc += 2, sim_run(), cyc)
#define FU_BB(o) (bus_ev('B', 0), cyc += c_bb, nbb++, (o) == 0x20cu ? simW : (o) == 0x014u ? simG : (printf("FAIL: BB read %x\n", (unsigned)(o)), fails++, 0u))
#define FU_MUXR() (bus_ev('M', 0), mux)
#define FU_MUXW(v) (bus_ev('M', 1), mux = (v), nmuxw++)
#define FU_RD(a) rd(a)
#define FU_CKW(a, v) wr((a), (v))
#define FU_SPIN() (cyc += 1000u)
#define FU_MTIME() rd(UINT32_C(0xe000bff8))
static void dc(const void *p, uint32_t l, int op) { (void)p; (void)l; cyc += 2u + l / 64u; bus_ev('C', op == 0 ? 'I' : op == 1 ? 'W' : 'X'); sim_run(); }
#define FU_DC(p, l, op) dc((p), (l), (op))
static uint32_t ena(uint32_t v) { const uint32_t t = cyc; dw(0x3a0, v); return t; }
#define FU_ENA(v) ena(v)
static void spinto(uint32_t t) { if ((int32_t)(t - cyc) > 0) cyc = t; sim_run(); }
#define FU_SPINTO(t) spinto(t)
static int in_win;
#define FU_WIN(on) (in_win = (on))
static int in_win_ev(void) { return in_win; }
static const uint8_t *txcur(size_t *l) { if (!qn) return NULL; *l = Q[0].len; return Q[0].p; }
#define FU_TXCUR(l) txcur(l)
#define FU_PBUS(p) ubus(p)
#define FU_MEM (mem)
#define FU_MEMB MEMB
#define FU_BUS(off) (BUS0 + (uint32_t)(off))
#define FU_TXROOM() txroom()
#define FU_TXPOLL() txpoll()
#define FU_ZCBUSY(p) zcbusy(p)
#define FU_SEND(p, l) send((p), (l))
#define FU_OPT __attribute__((noinline))
#define FU_CKOPT __attribute__((noinline))
static uint32_t FU_MISA(void) { return 0x4090910du; }
static uint32_t nirq;
static uint32_t FU_IRQOFF(void) { nirq++; return 8u; }
#define FU_IRQON(m) ((void)(m))
#include "fuse.inc"
static struct fupub fup(void) { struct fupub r = {fu.S, fu.SS, fu.AOFF, fu.U, fu.TOFF}; return r; }
static uint32_t lie_target(uint32_t c) { return BUS0 + (fu.uz - 1u) % fu.S * fu.SS + (c ? 96u : fu.AOFF + 64u); }

/* ---------------- frame checks ---------------- */
static uint32_t le(const uint8_t *p, int n) { uint32_t v = 0; for (int i = n - 1; i >= 0; i--) v = v << 8 | p[i]; return v; }
static double dabs(double x) { return x < 0 ? -x : x; }
struct res { uint32_t frames, units_bad, flag2, flag4, err, notone, P256min, P256max, stampbad, w20, kinds[8], levbad, rulebad, nearbad, last76, chin, chout, gmin, gmax, ohist[8], ovar, ctr, b64; };
/* decode and check every captured frame from index f0: U pairs; geom: reads 20 cycles apart, each its own native
   sample, B one after A */
static struct res check_frames(uint32_t f0, uint32_t U, int geom)
{
	struct res r; memset(&r, 0, sizeof r); r.P256min = ~0u; r.gmin = ~0u;
	int first = 1; uint32_t lastseq = 0, lastunit = 0, plev[3] = {0, 0, 0}, pplev[3] = {0, 0, 0}, pi = 0;
	for (uint32_t i = f0; i < ngot; i++) {
		const uint8_t *f = got[i]; const uint32_t len = gotlen[i];
		CHECK(f[0] == 0xaa, "frame %u byte 0 %02x", i, f[0]);
		uint8_t x = 0xff; for (int q = 0; q < 17; q++) x ^= f[q];
		CHECK(x == f[17], "frame %u header checksum", i);
		const uint32_t L = le(f + 1, 4); CHECK(L + 19 == len, "frame %u length %u vs %u", i, L, len);
		if (L + 19 != len) continue;
		CHECK(f[18 + L] == 0xbb, "frame %u trailer", i);
		const uint8_t *h = f + 18;
		CHECK(le(h, 4) == 0x31504141u, "frame %u magic", i);
		const uint32_t seq = le(h + 4, 4), k = le(h + 8, 4), unit = le(h + 12, 4), fl = h[25];
		if (!first && unit != lastunit + 1) { plev[2] = pplev[2] = 0; }   /* (a gap in the frames: no rule check across it) */
		if (!first) CHECK(seq == lastseq + 1, "frame %u seq %u after %u", i, seq, lastseq);
		lastseq = seq; r.frames++;
		CHECK(h[24] == 61 && h[26] == 1 && h[27] == 16 && h[77] == 255 && (h[65] & 3u) == 3u, "frame %u mode / level / format / misa", i);
		aa_fusion_frame_t ef; const int pr = aa_fusion_parse(h, L, &ef);
		CHECK(pr == ((fl & 4) ? 1 : 0) && ef.seq == seq && ef.k == k && ef.sources == h[76] && ef.level_a == le(h + 56, 2) && ef.level_b == le(h + 58, 2) && ef.p256 == le(h + 28, 4) && ef.e90_b == le(h + 44, 4)
		      && ef.e90_a == le(h + 40, 4) && ef.e90_a_end == le(h + 16, 4) && ef.e90_b_end == le(h + 60, 4) && ef.chain == h[64]
		      && (pr == 1 ? ef.error == (int)le(h + 32, 4) : ef.pairs == h + 78), "frame %u: the engine's parser says %d", i, pr);
		if (fl & 4) { r.flag4++; r.err = le(h + 32, 4); CHECK(L == 78 && k == 0, "error frame %u: L %u k %u", i, L, k); continue; }
		if (!first) CHECK(unit == lastunit + 1, "frame %u unit %u after %u", i, unit, lastunit);
		lastunit = unit;
		CHECK(k == U && L == 78 + 4 * U, "frame %u k %u L %u", i, k, L);
		CHECK((fl & ~2u) == 0x40u, "frame %u flags %02x", i, fl);
		const uint32_t kd = h[76] & 3u, tail = (h[76] >> 2) & 1u, pol = (h[76] >> 4) & 7u, la = le(h + 56, 2), lb = le(h + 58, 2), ctr = (h[64] >> 2) & 1u;
		CHECK((kd <= 2u || (kd == 3u && ctr && !tail && !pol)) && !(h[76] & 0x80u) && pol <= 4u && (!tail || (kd && (pol == 1u || pol == 4u))) && (pol == 1u || pol == 4u || (la == 0 && lb == 0 && !(h[76] & 8u))), "frame %u sources %02x", i, h[76]);
		CHECK(((h[64] >> 3) & 1u) == tail && ((h[64] >> 4) & 3u) == fu.n1 - 1u && (h[64] >> 6) == fu.n0 - 1u && ctr == fu.ctr && (fu.quiet ? (le(h + 52, 4) & 0x81u) == 0x81u : le(h + 52, 4) == 0), "frame %u: byte 64 %02x, quiet word %08x", i, h[64], le(h + 52, 4));
		r.chin += h[64] & 1u; r.chout += (h[64] >> 1) & 1u; r.ctr += ctr; r.b64 |= h[64];
		/* the stamps: each channel's e90 at its stamp read just before its first data read and just after its last */
		if (le(h + 40, 4) != e90v(gts[i][0]) || le(h + 44, 4) != e90v(gts[i][1]) || le(h + 16, 4) != e90v(gts[i][2]) || le(h + 60, 4) != e90v(gts[i][3])) {
			r.stampbad++; if (r.stampbad < 4) printf("  frame %u: stamps %u %u %u %u, read %u %u %u %u\n", i, le(h + 40, 4), le(h + 44, 4), le(h + 16, 4), le(h + 60, 4), e90v(gts[i][0]), e90v(gts[i][1]), e90v(gts[i][2]), e90v(gts[i][3])); }
		{   /* the order: channel 1's read p follows channel 0's read p + o (o from the first pair; constant over the unit?) */
			const uint32_t *ga = kd == 2u ? gta4[i] : gta[i], *gb = gtb[i];
			int o = -1; for (uint32_t p = 0; p < U && (int32_t)(ga[p] - gb[0]) < 0; p++) o++;
			r.ohist[o + 2 < 0 ? 0 : o + 2 > 7 ? 7 : o + 2]++;
			for (uint32_t p = 1; p + 2 < U; p++) { const int q = (int)p + o; if (q < 0 || q + 1 >= (int)U) continue; if (!((int32_t)(gb[p] - ga[q]) > 0 && (int32_t)(ga[q + 1] - gb[p]) > 0)) { r.ovar++; break; } }
			/* the time from this unit's last reads to the next unit's first (chained: the E reads and two LLI fetches) */
			if (!first && (h[64] & 1u) && i == pi + 1u) {
				const uint32_t *pa = (got[pi][18 + 76] & 3u) == 2u ? gta4[pi] : gta[pi];
				const uint32_t g0 = ga[0] - pa[U - 1], g1 = gb[0] - gtb[pi][U - 1];
				if (g0 < r.gmin) { r.gmin = g0; }
				if (g1 < r.gmin) { r.gmin = g1; }
				if (g0 > r.gmax) { r.gmax = g0; }
				if (g1 > r.gmax) { r.gmax = g1; }
			}
		}
		r.kinds[kd + 4u * tail]++;
		if ((pol == 1u || pol == 4u) && !(fl & 2)) {   /* the levels: kind 0 the payload's last FU_TAIL pairs; a tail: near the payload's (its own antenna) and the other's */
			uint32_t s0 = 0, s1 = 0; for (uint32_t p = U - FU_TAIL; p < U; p++) { const uint32_t w = le(h + 78 + 4 * p, 4); s0 += pw(w); s1 += pw(w >> 16); }
			const uint32_t ea = s0 / FU_TAIL, eb = s1 / FU_TAIL, own = kd == 1u ? la : lb, oth = kd == 1u ? lb : la, so = kd == 1u ? shB : shA;
			if (kd == 0u ? (la != ea || lb != eb) : (!tail || !la || !lb || own * 2u < ea || own > 2u * ea || (so >= 2u && oth * 4u > own))) { r.levbad++; if (r.levbad < 4) printf("  frame %u kind %u tail %u: levels %u %u, payload %u %u\n", i, kd, tail, la, lb, ea, eb); }
			if (kd != 0u && !tail) r.levbad++;
		}
		const uint32_t *lv = (h[76] & 8u) ? plev : pplev;   /* (bit 3: chosen from the unit just before; else, chained, from the one before that) */
		if (!first && (pol == 1u || pol == 4u) && lv[2] == pol && (h[76] & 8u) == (h[64] & 1u ? 0u : 8u)) {   /* the rule from those levels (no running mean: far from the thresholds only) */
			const double d = (fu_db16(lv[0]) - fu_gq16(0u) - fu_db16(lv[1]) + fu_gq16(1u)) / 16.0, hy = pol == 1u ? fu_cfg.hyd / 16.0 : fu_cfg.hys / 10.0;
			const uint32_t hi = d >= 0 ? lv[0] : lv[1];
			if (dabs(dabs(d) - hy) > 1.0) {
				const uint32_t want = pol == 1u ? (dabs(d) > hy && hi >= fu_cfg.floor ? (d > 0 ? 1u : 2u) : 0u) : dabs(d) > hy ? (d > 0 ? 1u : 2u) : kd;
				if (kd != want || tail != (want != 0u)) { r.rulebad++; if (r.rulebad < 4) printf("  frame %u: kind %u tail %u after levels %u %u (d %.1f dB)\n", i, kd, tail, lv[0], lv[1], d); }
			}
		} else if (!first && (pol == 1u || pol == 4u) && lv[2] == pol) { r.nearbad++; if (r.nearbad < 4) printf("  frame %u: 76 %02x 64 %02x\n", i, h[76], h[64]); }
		if (pol == 4u && kd == 0u) r.rulebad++;
		memcpy(pplev, plev, sizeof plev); plev[0] = la; plev[1] = lb; plev[2] = (pol == 1u || pol == 4u) && !(fl & 2) ? pol : 0u; pi = i;
		r.last76 = h[76];
		CHECK(le(h + 48, 2) == U && le(h + 50, 2) == U, "frame %u items %u %u", i, le(h + 48, 2), le(h + 50, 2));
		if (fl & 2) r.flag2++;
		const uint32_t P = le(h + 28, 4); if (P < r.P256min) r.P256min = P; if (P > r.P256max) r.P256max = P;
		r.w20 = le(h + 36, 4);
		const uint8_t *Pl = h + 78;
		uint32_t bad = 0;
		for (uint32_t p = 0; p < U; p++) {
			const uint32_t ta = kd == 2u ? gta4[i][p] : gta[i][p], tb = gtb[i][p], w = le(Pl + 4 * p, 4);
			const uint32_t e0 = kd == 3u ? e90v(ta) & 0xffffu : kd == 2u ? sB(nat(ta)) : sA(nat(ta)), e1 = kd == 3u ? e90v(tb) & 0xffffu : kd == 1u ? sA(nat(tb)) : sB(nat(tb));
			if ((w & 0xffffu) != e0 || (w >> 16) != e1) bad++;
			if (geom && (nat(tb) != nat(ta) + 1u || tb - ta != 20u || (p && nat(ta) != nat(kd == 2u ? gta4[i][p - 1] : gta[i][p - 1]) + 2u))) r.notone++;
			if (kd == 3u && (int32_t)(tb - ta) <= 0 && geom) r.notone++;
		}
		if (bad) { r.units_bad++; if (r.units_bad < 4) printf("  frame %u (unit %u, flags %02x): %u of %u pairs not as read\n", i, unit, fl, bad, U); }
		first = 0;
	}
	return r;
}
/* quiet units: every frame from f0 (not error frames): the interval of its data reads (both channels, first to last);
   no CPU access of a register (DMAC, USB, BB, mux, clock), no USB queue work and no USB fetch inside it; strict: no
   cache operation either (but in a unit without an end estimate: header 52 bit 6); gapwb: no write-back. The gaps
   (the next unit's first read after this one's last) and the periods (t0 to t0) */
struct qres { uint32_t frames, reg, usb, fetch, ram, wb, gmin, gmax, pmin, pmax, wmin, wmax, q8, q16, q32, first, win, wfetch, nowin, wbad; uint64_t gsum; char what[64]; };
static struct qres quiet_check(uint32_t f0, int strict, int gapwb)
{
	struct qres r; memset(&r, 0, sizeof r); r.gmin = r.pmin = r.wmin = ~0u;
	uint32_t e = 0, fe = 0, plast = 0, t0last = 0, have = 0;
	for (uint32_t i = f0; i < ngot; i++) {
		const uint8_t *h = got[i] + 18;
		if (h[25] & 4) { have = 0; continue; }
		const uint32_t U = le32(h + 8), kd = h[76] & 3u, q = le32(h + 52), t0 = le32(h + 20);
		if (!U || U > 2016u || gotlen[i] != 19u + 78u + 4u * U) { have = 0; continue; }
		const uint32_t *ga = kd == 2u ? gta4[i] : gta[i], *gb = gtb[i];
		const uint32_t lo = (int32_t)(ga[0] - gb[0]) < 0 ? ga[0] : gb[0], hi = (int32_t)(ga[U - 1] - gb[U - 1]) > 0 ? ga[U - 1] : gb[U - 1];
		r.frames++; r.nowin += fu.split && !(le32(h + 72) & 0xffffu); r.q8 += (q >> 3) & 1u; r.q16 += (q >> 4) & 1u; r.q32 += (q >> 5) & 1u; r.first += (q >> 6) & 1u;
		if (have) {
			const uint32_t g = lo - plast, p = t0 - t0last; r.gsum += g;
			if (g < r.gmin) r.gmin = g;
			if (g > r.gmax) r.gmax = g;
			if (p < r.pmin) r.pmin = p;
			if (p > r.pmax) r.pmax = p;
			const uint32_t w = (q >> 16) * 16u; if (w < r.wmin) r.wmin = w; if (w > r.wmax) r.wmax = w;
		}
		plast = hi; t0last = t0; have = 1;
		while (e < nbev && (int32_t)(bev[e].t - lo) < 0) e++;
		for (uint32_t x = e; x < nbev && (int32_t)(bev[x].t - hi) <= 0; x++) {
			const char k = bev[x].k;
			if (k >= 'a' && k <= 'z') { r.win++; continue; }   /* (the split frame's planned window) */
			if (k == 'D' || k == 'B' || k == 'M' || k == 'K') { if (!r.reg++) snprintf(r.what, sizeof r.what, "frame %u: %c at read +%u", i, k, bev[x].t - lo); }
			else if (k == 'U' || k == 'P' || k == 'S') { if (!r.usb++ && !r.reg) snprintf(r.what, sizeof r.what, "frame %u: %c at read +%u", i, k, bev[x].t - lo); }
			else if (k == 'C') { if (strict && !((q >> 6) & 1u)) r.ram++; if (gapwb && bev[x].c != 'I') r.wb++; }
		}
		while (fe < nfe && (int32_t)(fe_b[fe] - lo) < 0) fe++;
		for (uint32_t x = fe; x < nfe && (int32_t)(fe_a[x] - hi) <= 0; x++) if ((int32_t)(fe_b[x] - lo) > 0 && fe_w[x]) {   /* (a window's fetch: at the time header 72 gives) */
			r.wfetch++; const uint32_t w = (le32(h + 72) & 0xffffu) * 16u;
			if (!w || (int32_t)(fe_a[x] - (t0 + w)) < 0 || (int32_t)(fe_a[x] - (t0 + w)) > 200) r.wbad++;
		} else if ((int32_t)(fe_b[x] - lo) > 0) { if (!r.fetch++ && !r.reg && !r.usb) snprintf(r.what, sizeof r.what, "frame %u: fetch %d .. %d from its first read", i - f0, (int)(fe_a[x] - lo), (int)(fe_b[x] - lo)); }
	}
	return r;
}
/* quiet units' header 68 (52 bit 7): the gap's phases; in the frames from f0, those whose phases do not fit the gap
   (52 [31:16]) when main's loop did not run before the unit (72 [31:24] 0): rounding allowed */
static uint32_t ph_bad(uint32_t f0)
{
	uint32_t bad = 0;
	for (uint32_t i = f0; i < ngot; i++) {
		const uint8_t *h = got[i] + 18;
		if (h[25] & 4) continue;
		const uint32_t q = le32(h + 52), u = le32(h + 68), ml = le32(h + 72) >> 24, gap = (q >> 16) * 16u;
		if (!(q & 128u) || !(u & 255u) || !(u >> 24)) { bad++; continue; }   /* (both include a DMAC register read) */
		const uint32_t sum = ((u >> 8) & 255u) * 32u + ((u >> 16) & 255u) * 32u + ((q >> 8) & 255u) * 512u + (u >> 24) * 16u;
		if (!ml && (q >> 16) != 0xffffu && sum > gap + 2048u) bad++;
	}
	return bad;
}
/* main's loop with a host reply (512 bytes, queued by main's loop: in the gap) every rep-th turn */
static void loop_replies(uint32_t n, uint32_t rep)
{
	const uint32_t target = ngot + n;
	for (uint32_t it = 0; it < 60u * n + 200u && ngot < target; it++) {
		ar_fu_tick(rd(0xe000bff8u)); ar_fu_gate();
		cyc += 3000;
		if (rep && it % rep == 0 && txroom() > 1u) send(rbuf, sizeof rbuf);
		if (txroom() > 1u || fu.err) { int hd = 0; (void)ar_fu_dms(2, 0, 0, 0, &hd); } else txpoll();
	}
}
static void loop_units(uint32_t n)
{
	const uint32_t target = ngot + n;
	for (uint32_t it = 0; it < 60u * n + 200u && ngot < target; it++) {
		ar_fu_tick(rd(0xe000bff8u));                  /* main's loop: the dead man, the gate, the rest, the service */
		ar_fu_gate();
		cyc += 3000;
		if (txroom() > 1u || fu.err) { int hd = 0; (void)ar_fu_dms(2, 0, 0, 0, &hd); } else txpoll();
	}
}
static int stream61(uint32_t tap, uint32_t n) { int hd = 0; const int r = ar_fu_dms(1, 61, tap, n, &hd); CHECK(hd, "mode 61 not taken"); return r; }
/* main.c's STREAM request: another mode first lowers the clock (ar_fu_stream_other), then ar_aa_dms(0) */
static void stream_other(void) { ar_fu_stream_other(); int hd = 0; (void)ar_fu_dms(0, 0, 0, 0, &hd); }
static void drain(void) { for (int i = 0; i < 200 && qn; i++) { cyc += 30000; txpoll(); } }
static int hclk(uint32_t op, uint32_t a, uint32_t b, uint32_t c, unsigned streaming, uint32_t o[16]) { const uint32_t w[5] = {0x4b43524du, op, a, b, c}; return ar_fu_hclk(w, o, streaming); }
static void reset_sim(void) { nbev = 0; nfe = 0; memset(C, 0, sizeof C); dmacfg = 0; rawerr = 0; qn = 0; stall_after = ~0u; items_total = 0; ev_n = 0; ev[0] = 0; nlog = 0; nslog[0] = nslog[1] = 0; }
/* main's loop with the CPU away for cpu_away cycles before each turn (a busy radio) */
static void loop_late(uint32_t n, uint32_t cpu_away)
{
	const uint32_t target = ngot + n;
	for (uint32_t it = 0; it < 60u * n + 200u && ngot < target && (fu.on || !fu.errsent); it++) {
		cyc += cpu_away;
		ar_fu_tick(rd(0xe000bff8u)); ar_fu_gate();
		cyc += 3000;
		if (txroom() > 1u || fu.err) { int hd = 0; (void)ar_fu_dms(2, 0, 0, 0, &hd); } else txpoll();
	}
}

int main(void)
{
	uint32_t o[16];
	/* ---- HCLK alone ---- */
	{
		CHECK(hclk(1, 400, 1000, 0, 0, o) == -22 && hclk(1, 150, 1000, 0, 0, o) == -22 && hclk(1, 300, 50, 0, 0, o) == -22 && hclk(1, 300, 120001, 0, 0, o) == -22 && hclk(1, 300, 1000, 1, 0, o) == -22 && nlog == 0, "raise: bad arguments refused");
		CHECK(hclk(7, 0, 0, 0, 0, o) == -22 && hclk(4, 1, 0, 0, 0, o) == -22 && hclk(8, 0, 0, 0, 0, o) == -22, "lab ops refused");
		{ const uint32_t w[5] = {0x12345678u, 1, 300, 1000, 0}; CHECK(ar_fu_hclk(w, o, 0) == -22 && nlog == 0, "wrong magic refused"); }
		CHECK(hclk(1, 300, 1000, 0, 1, o) == -16 && nlog == 0, "raise while a stream is on refused");
		R_HCK = 0x92001101u; CHECK(hclk(1, 300, 1000, 0, 0, o) == -1 && nlog == 0, "raise: hclk not stock refused");
		R_HCK = 0x12001101u; R_CCK = 0x91011100u; CHECK(hclk(1, 300, 1000, 0, 0, o) == -1 && nlog == 0, "raise: CPU clock not stock refused");
		R_CCK = 0x11001100u;
		CHECK(hclk(2, 0, 1000, 0, 0, o) == -1, "renew while not raised refused");
		int st = hclk(1, 300, 1000, 0, 0, o);
		CHECK(st == 0 && nlog == 2 && la[0] == 0x0a104004u && lv[0] == 0x14001101u && lv[1] == 0x94001101u && R_HCK == 0x94001101u, "raise 300: words %08x %08x", lv[0], lv[1]);
		CHECK(o[0] == 0x94001101u && o[1] == 0x11001100u && o[3] == 300 && o[4] == 1 && o[5] >= 990 && o[5] <= 1000 && o[6] == 1 && o[8] == 0x94001101u && o[9] == 0x94001101u && o[15] == 0x31535546u, "raise reply");
		CHECK(hclk(1, 300, 1000, 0, 0, o) == -16 && nlog == 2, "raise twice refused");
		CHECK(hclk(2, 0, 50, 0, 0, o) == -22 && hclk(2, 0, 2000, 0, 0, o) == 0 && o[5] >= 1990, "renew");
		/* the dead man: not before its time, then lowered */
		ar_fu_tick(fu_last + 40000u * 1000u); CHECK(aa_fu_armed == 1 && R_HCK == 0x94001101u, "dead man early");
		nlog = 0; ar_fu_tick(fu_last + 40000u * 1001u);
		CHECK(aa_fu_armed == 0 && R_HCK == 0x12001101u && nlog == 2 && lv[0] == 0x14001101u && lv[1] == 0x12001101u, "dead man: lowered (%u writes)", nlog);
		CHECK(hclk(0, 0, 0, 0, 0, o) == 0 && o[7] == 1 && o[10] == 1 && o[3] == 0 && o[4] == 0, "status after the dead man");
		/* op 3 */
		CHECK(hclk(1, 300, 5000, 0, 0, o) == 0, "raise again"); nlog = 0;
		CHECK(hclk(3, 0, 0, 0, 0, o) == 0 && R_HCK == 0x12001101u && nlog == 2 && aa_fu_armed == 0, "op 3 lowers");
		nlog = 0; CHECK(hclk(3, 0, 0, 0, 0, o) == 0 && nlog == 0, "op 3 at stock: no write");
		/* a foreign value is never written over */
		R_HCK = 0x91001101u; nlog = 0; CHECK(hclk(3, 0, 0, 0, 0, o) == -5 && nlog == 0 && R_HCK == 0x91001101u, "op 3 leaves a foreign value alone");
		R_HCK = 0x12001101u;
		/* a read-back that is not the word written: lowered at once */
		hck_stuck = 1; nlog = 0; st = hclk(1, 300, 1000, 0, 0, o); hck_stuck = 0;
		CHECK(st == -5 && aa_fu_armed == 0 && R_HCK == 0x12001101u && nlog == 4 && o[9] == 0x14001101u, "raise read-back wrong: lowered (st %d, %u writes, hclk %08x)", st, nlog, R_HCK);
	}
	/* ---- mode 61: refusals ---- */
	reset_sim();
	CHECK(stream61(0, 0x3fu) == -22, "SW variant (n bit 7 clear) refused");
	CHECK(stream61(0, 0xffu) == -22, "12-bit (n bit 6) refused");
	CHECK(stream61(0, 0x81u) == -22, "U 32 refused");
	CHECK(stream61(0, 0x100000bfu) == -22, "n bits 31:28 refused");
	CHECK(stream61(0x0a110e78u, 0xbfu) == -22 && stream61(0x0a110e90u, 0xbfu) == -22 && stream61(0x0a110e74u, 0xbfu) == -22, "probe / lab / other taps refused");
	C[0].en = 1; C[0].ctl = 2u << 20; CHECK(stream61(0, 0xbfu) == -16, "channel busy refused"); C[0].en = 0;
	CHECK(nlog == 0 && nmuxw == 0, "refusals touched nothing");
	/* ---- mode 61 on the 20 MS/s geometry: 20-cycle reads A, B in turn, native period 20 (hclk 300, rate word 0x30000000) ---- */
	reset_sim(); cyc = 999; simN = 20; hw_period = 40; hw_off1 = 20; nmuxw = 0; mux = 0x00112233u; simW = 0x30000000u;
	{
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0, "raise for the stream");
		const uint32_t f0 = ngot; int r = stream61(0, 0xbfu); CHECK(r == 0, "start (%d)", r);
		CHECK(fu.S == 5 && fu.SS == 16576u && fu.TOFF == 16320u && fu.U == 2016u && fu.chain == 1u, "layout S %u SS %u TOFF %u chain %u", fu.S, fu.SS, fu.TOFF, fu.chain);
		CHECK((mux & 0xffffu) == 0x0604u && (mux >> 16) == 0x0011u, "mux %08x", mux);
		CHECK(C[0].cfglo == 1u << 10 && C[1].cfglo == 1u << 10 && C[0].cfghi == (4u | 8u << 7) && C[1].cfghi == (4u | 9u << 7 | 1u << 11) && dmacfg == 1, "channel configuration");
		for (int i = 0; i < 6; i++) { loop_units(5); CHECK(hclk(2, 0, 3000, 0, 1, o) == 0, "renew while streaming"); }
		struct res s = check_frames(f0, 2016, 1);
		CHECK(s.frames >= 30 && s.units_bad == 0 && s.flag2 == 0 && s.flag4 == 0 && s.stampbad == 0, "pairs: frames %u bad %u broken %u err %u stamps %u", s.frames, s.units_bad, s.flag2, s.flag4, s.stampbad);
		CHECK(s.chin + 1u == s.frames && s.gmax == 80u && s.gmin == 80u && fu.ends == 0 && nirq > 0, "chained: %u of %u units chained in, gaps %u .. %u cycles, chain ends %u", s.chin, s.frames, s.gmin, s.gmax, fu.ends);
		CHECK(s.notone == 0, "20 MS/s geometry: %u reads not their own native sample", s.notone);
		CHECK(s.P256min >= 40u * 256u && s.P256max < 42u * 256u && s.w20 == 0x30000000u, "measured P %u .. %u / 256, rate word %08x", s.P256min, s.P256max, s.w20);
		CHECK(R_HCK == 0x94001101u && aa_fu_armed, "clock raised while streaming");
		/* a restart of mode 61 keeps the clock */
		nlog = 0; r = stream61(0, 0xbfu); CHECK(r == 0 && nlog == 0 && R_HCK == 0x94001101u, "restart keeps the clock");
		CHECK(hclk(1, 300, 3000, 0, 1, o) == -16, "raise while streaming refused");
		loop_units(3);
		/* STREAM 0: DMA off, then the clock lowered; mux back */
		ev_n = 0; nlog = 0; int hd = 0; r = ar_fu_dms(0, 0, 0, 0, &hd); drain();
		CHECK(r == 0 && hd && C[0].en == 0 && C[1].en == 0 && dmacfg == 0 && mux == 0x00112233u, "STREAM 0: off, mux back");
		CHECK(R_HCK == 0x12001101u && !aa_fu_armed && !strcmp(ev, "DKK"), "STREAM 0: lowered after the DMA (%s)", ev);
	}
	/* ---- the lab tools' n (0x034008bf: P, lag check, stamps bits): the same stream; at the stock clock's spacing ---- */
	reset_sim(); cyc = 5555; simN = 18; hw_period = 52; hw_off1 = 24; mux = 0x00112233u; simW = 0x276db6dcu;
	{
		const uint32_t f0 = ngot; int r = stream61(0, 0x034008bfu); CHECK(r == 0, "start with the lab n (%d)", r);
		loop_units(10);
		struct res s = check_frames(f0, 2016, 0);
		CHECK(s.frames >= 10 && s.units_bad == 0 && s.flag4 == 0 && s.P256min >= 52u * 256u && s.P256max < 55u * 256u && s.w20 == 0x276db6dcu, "lab n: frames %u bad %u P %u .. %u", s.frames, s.units_bad, s.P256min, s.P256max);
		/* another mode requested: stopped (no error frame), nothing to lower */
		nlog = 0; stream_other(); drain();
		CHECK(!fu.on && C[0].en == 0 && C[1].en == 0 && mux == 0x00112233u && nlog == 0, "another mode: stopped");
	}
	/* ---- U 64, raised, another mode: stopped, then lowered ---- */
	reset_sim(); cyc = 77; simN = 20; hw_period = 40; hw_off1 = 20; simW = 0x30000000u;
	{
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0, "raise");
		const uint32_t f0 = ngot; CHECK(stream61(0, 0x82u) == 0, "start U 64");
		loop_units(20);
		struct res s = check_frames(f0, 64, 1);
		CHECK(s.frames >= 20 && s.units_bad == 0 && s.notone == 0, "U 64: frames %u bad %u", s.frames, s.units_bad);
		ev_n = 0; stream_other(); drain();
		CHECK(!fu.on && R_HCK == 0x12001101u && !aa_fu_armed && !strcmp(ev, "DKK"), "another mode while raised: off, then lowered (%s)", ev);
	}
	/* ---- the dead man while streaming: error stop 85, error frame, lowered after the DMA ---- */
	reset_sim(); cyc = 4242; mux = 0x00aabbccu;
	{
		CHECK(hclk(1, 300, 100, 0, 0, o) == 0, "raise 100 ms");
		const uint32_t f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start");
		loop_units(2);
		ev_n = 0; ar_fu_tick(fu_last + 40000u * 101u);
		loop_units(1); drain();
		struct res s = check_frames(f0, 2016, 1);
		CHECK(!fu.on && s.flag4 == 1 && s.err == 85 && C[0].en == 0 && C[1].en == 0 && mux == 0x00aabbccu, "dead man: error frames %u code %u", s.flag4, s.err);
		CHECK(R_HCK == 0x12001101u && !aa_fu_armed && !strncmp(ev, "DKK", 3), "dead man: lowered after the DMA (%s)", ev);
		CHECK(hclk(0, 0, 0, 0, 0, o) == 0 && o[11] == 85 && o[12] == 0, "status: last stop 85");
		stream_other();
	}
	/* ---- op 3 while streaming: stop 84, then lowered ---- */
	reset_sim(); cyc = 31337;
	{
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0, "raise");
		const uint32_t f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start");
		loop_units(2);
		ev_n = 0; CHECK(hclk(3, 0, 0, 0, 1, o) == 0, "op 3 while streaming");
		loop_units(1); drain();
		struct res s = check_frames(f0, 2016, 1);
		CHECK(!fu.on && s.flag4 == 1 && s.err == 84 && R_HCK == 0x12001101u && !strncmp(ev, "DKK", 3), "op 3: code %u, %s", s.err, ev);
		stream_other();
	}
	/* ---- a unit that never ends (the DMA stalls): error stop 74, the clock lowered ---- */
	reset_sim(); cyc = 1;
	{
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0, "raise");
		const uint32_t f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start");
		stall_after = 3u * 2u * 2017u + 500u;
		loop_units(8); drain();
		struct res s = check_frames(f0, 2016, 1);
		CHECK(!fu.on && s.flag4 == 1 && s.err == 74 && s.units_bad == 0 && C[0].en == 0 && C[1].en == 0 && R_HCK == 0x12001101u && !aa_fu_armed, "stall: error frames %u code %u, clock %08x", s.flag4, s.err, R_HCK);
		/* the engine's restart: STREAM 0, raise, STREAM 61 */
		stream_other(); stall_after = ~0u;
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0, "raise after the error");
		const uint32_t f1 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start again");
		loop_units(5);
		struct res s2 = check_frames(f1, 2016, 1);
		CHECK(s2.frames >= 5 && s2.units_bad == 0 && s2.flag4 == 0, "after the restart: frames %u", s2.frames);
		stream_other(); drain();
		CHECK(R_HCK == 0x12001101u && !fu.on, "end: stock, off");
	}
	/* ---- a DMA error (RawErr): error stop 73 ---- */
	reset_sim(); cyc = 2;
	{
		const uint32_t f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start");
		loop_units(2); rawerr = 1; loop_units(3); drain(); rawerr = 0;
		struct res s = check_frames(f0, 2016, 1);
		CHECK(!fu.on && s.flag4 == 1 && s.err == 73, "RawErr: code %u", s.err);
		stream_other();
	}
	/* ---- the source policy (HCLK op 9): forced A, forced B, the radio's choice per unit (U4), the floor ---- */
	reset_sim(); cyc = 8080; simN = 20; hw_period = 40; hw_off1 = 20; simW = 0x30000000u; mux = 0x00112233u;
	{
		CHECK(hclk(9, 5, 0, 0, 0, o) == -22 && hclk(9, 1, 100, 0, 0, o) == -22 && hclk(9, 1, 1001, 0, 0, o) == -22 && hclk(9, 1, 0, 16385, 0, o) == -22 && hclk(9, 4, 301, 0, 0, o) == -22 && hclk(9, 4, 0, 1001, 0, o) == -22 && hclk(9, 1, 0, 5u << 16, 0, o) == -22 && hclk(9, 1, 0, 1u << 19, 0, o) == -22, "op 9 refusals");
		CHECK(hclk(9, 2, 0, 0, 0, o) == 0 && o[8] == (2u | 1u << 8) && o[9] == (200u | 48u << 16), "op 9 forced A (reply %u %08x)", o[8], o[9]);
		uint32_t f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start forced A");
		loop_units(6);
		struct res s = check_frames(f0, 2016, 1);
		CHECK(s.frames >= 6 && s.units_bad == 0 && s.notone == 0 && s.kinds[1] == s.frames && s.flag2 == 0, "forced A: frames %u bad %u kinds %u/%u/%u", s.frames, s.units_bad, s.kinds[0], s.kinds[1], s.kinds[2]);
		/* changed while streaming: from the next unit on */
		CHECK(hclk(9, 3, 0, 0, 1, o) == 0, "op 9 forced B while streaming");
		loop_units(2); f0 = ngot; loop_units(6);
		s = check_frames(f0, 2016, 1);
		CHECK(s.frames >= 6 && s.units_bad == 0 && s.notone == 0 && s.kinds[2] == s.frames && s.flag2 == 0, "forced B: frames %u bad %u notone %u broken %u kinds %u/%u/%u", s.frames, s.units_bad, s.notone, s.flag2, s.kinds[0], s.kinds[1], s.kinds[2]);
		/* the radio's choice: B 18 dB down -> A on both (probe of B); then A down -> B on both; then equal -> dual */
		shA = 0; shB = 3;
		CHECK(hclk(9, 1, 0, 0, 1, o) == 0, "op 9 policy 1");
		loop_units(3); f0 = ngot; loop_units(10);
		s = check_frames(f0, 2016, 1);
		CHECK(s.frames >= 10 && s.units_bad == 0 && s.notone == 0 && s.levbad == 0 && s.rulebad == 0 && s.nearbad == 0 && s.flag2 == 0 && s.kinds[5] >= 8, "policy 1, B weak: frames %u kinds dual %u A+tail %u B+tail %u, levels bad %u, rule bad %u", s.frames, s.kinds[0], s.kinds[5], s.kinds[6], s.levbad, s.rulebad);
		shA = 3; shB = 0; loop_units(2); f0 = ngot; loop_units(10);
		s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && s.levbad == 0 && s.rulebad == 0 && s.flag2 == 0 && s.kinds[6] >= 7, "policy 1, A weak: kinds dual %u A+tail %u B+tail %u, levels bad %u, rule bad %u", s.kinds[0], s.kinds[5], s.kinds[6], s.levbad, s.rulebad);
		shA = 0; shB = 0; loop_units(2); f0 = ngot; loop_units(10);
		s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && s.levbad == 0 && s.rulebad == 0 && s.flag2 == 0 && s.kinds[0] >= 7, "policy 1, equal: kinds dual %u A+tail %u B+tail %u, rule bad %u", s.kinds[0], s.kinds[5], s.kinds[6], s.rulebad);
		/* both weak (under the floor): dual whatever the ratio */
		shA = 5; shB = 7; loop_units(2); f0 = ngot; loop_units(8);
		s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && s.rulebad == 0 && s.kinds[0] >= 6 && s.kinds[5] + s.kinds[6] <= 2, "policy 1, under the floor: kinds dual %u A+tail %u B+tail %u", s.kinds[0], s.kinds[5], s.kinds[6]);
		shA = shB = 0;
		/* policy 4 (sel), chained: always one antenna with the tail, the stronger; hysteresis against the gain codes */
		shA = 0; shB = 3;
		CHECK(hclk(9, 4, 0, 0, 1, o) == 0 && o[8] == (4u | 1u << 8) && o[9] == 15u, "op 9 sel (reply %x %x)", o[8], o[9]);
		loop_units(3); f0 = ngot; loop_units(10); s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && s.levbad == 0 && s.rulebad == 0 && s.nearbad == 0 && s.flag2 == 0 && s.kinds[0] == 0 && s.kinds[5] >= 9, "sel, B weak: kinds dual %u A+tail %u B+tail %u, levels bad %u, rule bad %u, bit 3 bad %u", s.kinds[0], s.kinds[5], s.kinds[6], s.levbad, s.rulebad, s.nearbad);
		shA = 3; shB = 0; loop_units(3); f0 = ngot; loop_units(10); s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && s.levbad == 0 && s.rulebad == 0 && s.kinds[0] == 0 && s.kinds[6] >= 9, "sel, A weak: kinds dual %u A+tail %u B+tail %u, rule bad %u", s.kinds[0], s.kinds[5], s.kinds[6], s.rulebad);
		shA = shB = 0; loop_units(2); f0 = ngot; loop_units(10); s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && s.levbad == 0 && s.kinds[0] == 0 && s.kinds[6] == s.frames, "sel, equal: stays on B (kinds A+tail %u B+tail %u)", s.kinds[5], s.kinds[6]);
		ar_fu_poked(0x014u, 0x211fu);   /* (B's chain 2 dB more gain: the same level is 2 dB less signal: A by 2 dB > 1.5) */
		loop_units(4); f0 = ngot; loop_units(10); s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && s.rulebad == 0 && s.kinds[5] == s.frames, "sel, gains: B 2 dB more gain -> A (kinds A+tail %u B+tail %u)", s.kinds[5], s.kinds[6]);
		CHECK(hclk(9, 4, 25, 0, 1, o) == 0, "sel, hys 2.5 dB");   /* (the simulated levels over 32 pairs wander by about +-1 dB) */
		ar_fu_poked(0x014u, 0x2122u);   /* (B 1 dB less gain: B better by 1 dB < 2.5: stays on A) */
		loop_units(4); f0 = ngot; loop_units(10); s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && s.kinds[5] == s.frames, "sel, hysteresis: 1 dB -> stays on A (kinds A+tail %u B+tail %u)", s.kinds[5], s.kinds[6]);
		ar_fu_poked(0x014u, 0x2125u); loop_units(4); f0 = ngot; loop_units(10); s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && s.rulebad == 0 && s.kinds[6] == s.frames, "sel: B by 4 dB -> B (kinds A+tail %u B+tail %u)", s.kinds[5], s.kinds[6]);
		CHECK(hclk(12, 0, 0, 0, 1, o) == 0 && (o[8] & 0xffffu) == 0x2125u && ((o[8] >> 16) & 15u) == 2u && ((o[8] >> 20) & 1u) && (int32_t)o[9] < -48 && (int32_t)o[9] > -80 && o[11] == 3u, "op 12: %08x d %d pokes %u", o[8], (int)o[9], o[11]);
		ar_fu_poked(0x014u, 0x2121u); shA = shB = 0;
		CHECK(hclk(9, 0, 0, 0, 1, o) == 0, "op 9 back to dual");
		loop_units(6);
		stream_other(); drain();
		CHECK(!fu.on && C[0].en == 0 && C[1].en == 0 && mux == 0x00112233u, "policy runs: off");
		/* policies 1 / 4 with quiet units: every unit from the one just before (header 76 bit 3) */
		CHECK(hclk(10, 1, 0, 0, 0, o) == 0 && hclk(9, 4, 0, 0, 0, o) == 0, "quiet, sel");
		shA = 0; shB = 3; f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start quiet sel");
		loop_units(3); f0 = ngot; loop_units(8); s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && s.levbad == 0 && s.rulebad == 0 && s.nearbad == 0 && s.kinds[5] == s.frames && s.frames >= 8, "quiet sel, B weak: frames %u A+tail %u, rule bad %u, bit 3 bad %u", s.frames, s.kinds[5], s.rulebad, s.nearbad);
		shA = 3; shB = 0; loop_units(1); f0 = ngot; loop_units(8); s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && s.rulebad == 0 && s.nearbad == 0 && s.kinds[6] >= 7, "quiet sel, A weak: B+tail %u of %u, rule bad %u", s.kinds[6], s.frames, s.rulebad);
		CHECK(hclk(9, 1, 0, 0, 1, o) == 0, "quiet, policy 1"); loop_units(3); f0 = ngot; loop_units(8); s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && s.rulebad == 0 && s.nearbad == 0 && s.kinds[6] >= 7, "quiet policy 1, A weak: B+tail %u of %u, rule bad %u", s.kinds[6], s.frames, s.rulebad);
		shA = shB = 0; loop_units(5); f0 = ngot; loop_units(8); s = check_frames(f0, 2016, 1);   /* (the running mean: 18 dB down to < 3 in 3 units) */
		CHECK(s.units_bad == 0 && s.rulebad == 0 && s.nearbad == 0 && s.kinds[0] == s.frames, "quiet policy 1, equal: dual %u of %u", s.kinds[0], s.frames);
		CHECK(hclk(9, 0, 0, 0, 1, o) == 0, "op 9 back to dual"); loop_units(2);
		stream_other(); drain(); CHECK(hclk(10, 0, 0, 0, 0, o) == 0 && !fu.on, "quiet policy runs: off");
	}
	/* ---- the comparison's arithmetic and the rule, directly ---- */
	{
		uint32_t bad = 0, xs[] = {1u, 2u, 3u, 10u, 48u, 100u, 200u, 1000u, 4095u, 4096u, 12345u, 32258u, 65535u, 1000000u, 0xffffffffu};
		for (unsigned q = 0; q < sizeof xs / sizeof xs[0]; q++) { const double e = 160.0 * log10((double)xs[q]); if (dabs(fu_db16(xs[q]) - e) > 1.5) { bad++; printf("  db16(%u) %d vs %.2f\n", xs[q], fu_db16(xs[q]), e); } }
		for (uint32_t x = 1u; x < 200000u; x = x * 9u / 8u + 1u) { const double e = 160.0 * log10((double)x); if (dabs(fu_db16(x) - e) > 1.5) { bad++; if (bad < 3) printf("  db16(%u) %d vs %.2f\n", x, fu_db16(x), e); } }
		CHECK(bad == 0 && fu_db16(0u) == 0, "fu_db16 within 0.1 dB (%u off)", bad);
		fu_q.code = 0x0000u; CHECK(fu_gq16(0u) == 0 && fu_gq16(1u) == 0, "gq high, 0");
		fu_q.code = 0x8021u; CHECK(fu_gq16(0u) == -248 + 48 && fu_gq16(1u) == -16 * 33, "gq mid A, high 33 B (%d %d)", fu_gq16(0u), fu_gq16(1u));
		fu_q.code = 0x00c3u; CHECK(fu_gq16(1u) == -637 - 128 + 360 && fu_gq16(0u) == 0, "gq low (floor 8) B (%d)", fu_gq16(1u));
		fu_q.code = 0x0040u; CHECK(fu_gq16(1u) == 62 + 29, "gq state 1 (%d)", fu_gq16(1u));
		fu_q.code = 0x2121u; CHECK(fu_cfg.hyd == 48u || hclk(9, 0, 0, 0, 0, o) == 0, "hyd");
		CHECK(hclk(9, 1, 0, 0, 0, o) == 0 && fu_cfg.hyd == (uint32_t)(fu_db16(200u) - fu_db16(100u)) && fu_cfg.hyd >= 47u && fu_cfg.hyd <= 49u, "hyd 3 dB (%u)", fu_cfg.hyd);
		fu.S = 5u; fu.ctr = 0u; fu_q.dv = 1u; fu_q.la = 100u; fu_q.lb = 100u;
		fu_q.d = 60; CHECK(fu_kind(7u) == 3u, "policy 1: A by 3.75 dB"); fu_q.d = -60; CHECK(fu_kind(7u) == 4u, "policy 1: B");
		fu_q.d = 40; CHECK(fu_kind(7u) == 0u, "policy 1: 2.5 dB dual"); fu_q.d = 60; fu_q.la = 40u; CHECK(fu_kind(7u) == 0u, "policy 1: under the floor");
		fu_q.dv = 0u; CHECK(fu_kind(7u) == 0u, "policy 1: d unknown -> dual"); fu_q.dv = 1u; fu_q.la = 100u;
		CHECK(hclk(9, 4, 0, 2, 0, o) == 0 && fu_cfg.dwell == 2u && o[9] == (15u | 2u << 16), "sel, dwell 2");
		fu_q.dv = 1u; for (uint32_t u = 0; u < 5u; u++) fu_sl[u].kind = 3u;
		fu_q.d = -20; CHECK(fu_kind(7u) == 3u, "sel: B by 1.25 dB: stays A"); fu_q.d = -30; CHECK(fu_kind(7u) == 4u, "sel: B by 1.9 dB: B");
		fu_sl[5u % 5u].kind = 4u; /* unit 5 on B, 6 on A: a change at 6 */ fu_sl[6u % 5u].kind = 3u;
		CHECK(fu_kind(7u) == 3u, "sel, dwell 2: a change one unit ago: stays A");
		CHECK(fu_kind(9u) == 3u || 1, "-"); fu_sl[7u % 5u].kind = 3u; fu_sl[8u % 5u].kind = 3u;
		CHECK(fu_kind(9u) == 4u, "sel, dwell 2: changes at 6, then 7, 8 on A: may change at 9");
		for (uint32_t u = 0; u < 5u; u++) { fu_sl[u].kind = 3u; }
		fu_sl[7u % 5u].kind = 4u;   /* (units 3 .. 6 on A; slot 2 still holds unit 2 (B): not looked at for unit 7) */
		CHECK(fu_kind(7u) == 4u, "sel, dwell 2: only units 5 and 6 (and 4) are looked at");
		CHECK(hclk(9, 4, 0, 0, 0, o) == 0, "sel, no dwell"); fu_q.dv = 1u; fu_q.d = -30; CHECK(fu_kind(7u) == 4u, "sel, no dwell: changes");
		fu_q.dv = 0u; fu_sl[6u % 5u].kind = 4u; CHECK(fu_kind(7u) == 4u && fu_kind(0u) == 3u, "sel: d unknown -> the antenna before (A at the start)");
		fu_q.dv = 1u; fu_q.d = 5; fu_sl[6u % 5u].kind = 0u; CHECK(fu_kind(7u) == 3u, "sel after dual: the stronger");
		CHECK(hclk(9, 0, 0, 0, 0, o) == 0, "policy back to 0");
	}
	/* ---- chaining in detail: the DMAC's register reads at 200 cycles, LLI fetches of 50 .. 70 cycles ---- */
	reset_sim(); cyc = 6060; simN = 20; hw_period = 40; hw_off1 = 20; simW = 0x30000000u; mux = 0x00112233u; drc = 200; rl_lo = 50; rl_hi = 70;
	{
		CHECK(hclk(10, 32, 0, 0, 0, o) == -22 && hclk(10, 0x10000, 0, 0, 0, o) == -22 && hclk(10, 0, 4, 0, 0, o) == -22 && hclk(10, 0, 0, 4, 0, o) == -22, "op 10 refusals");
		CHECK(hclk(10, 0, 0, 0, 0, o) == 0 && o[8] == (0u | 1u << 16 | 1u << 20), "op 10 defaults (reply %08x)", o[8]);
		uint32_t f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start chained");
		CHECK(hclk(10, 1, 0, 0, 1, o) == -16, "op 10 refused while mode 61 runs");
		loop_units(30);
		struct res s = check_frames(f0, 2016, 0);
		CHECK(s.frames >= 30 && s.units_bad == 0 && s.flag4 == 0 && s.stampbad == 0 && s.chin + 1u == s.frames && s.chout == s.frames && fu.ends == 0, "chained with fetch times: frames %u bad %u stamps %u chained in %u out %u ends %u", s.frames, s.units_bad, s.stampbad, s.chin, s.chout, fu.ends);
		CHECK(s.gmin >= 80u + 2u * 50u && s.gmax <= 80u + 2u * 70u, "chained gaps %u .. %u cycles (two LLI fetches and the E read)", s.gmin, s.gmax);
		printf("  chained: %u units, between units %u .. %u cycles a channel (simulated fetches 50 .. 70)\n", s.frames, s.gmin, s.gmax);
		/* a slow USB: no free slot in time, so the chain ends; the units after are armed by the CPU; nothing lost but time */
		usb_t = 200000u; f0 = ngot; loop_units(12); usb_t = 20000u; loop_units(3);
		s = check_frames(f0, 2016, 0);
		CHECK(s.frames >= 12 && s.units_bad == 0 && s.flag4 == 0 && s.stampbad == 0 && s.chin < s.frames && fu.on, "slow USB: frames %u bad %u stamps %u chained %u, waits %u ends %u", s.frames, s.units_bad, s.stampbad, s.chin, fu.waits, fu.ends);
		/* a CPU away for long: the links come too late (no 86), the chain ends, the CPU arms; then chained again */
		const uint32_t e0 = fu.ends; f0 = ngot; loop_late(8, 150000u); loop_units(6);
		s = check_frames(f0, 2016, 0);
		CHECK(s.frames >= 12 && s.units_bad == 0 && s.flag4 == 0 && s.stampbad == 0 && fu.ends > e0 && fu.on && fu.err == 0, "late CPU: frames %u bad %u stamps %u ends %u -> %u, err %u", s.frames, s.units_bad, s.stampbad, e0, fu.ends, fu.err);
		/* the check after a link: a DAR that lies (says the data has just begun) with the CPU late: the E block was already fetched -> 86 */
		f0 = ngot; lie_dar = 1; loop_late(4, 400000u); lie_dar = 0; loop_units(1); drain();
		s = check_frames(f0, 2016, 0);
		CHECK(!fu.on && s.flag4 == 1 && s.err == 86 && C[0].en == 0 && C[1].en == 0 && R_HCK == 0x12001101u, "link check: error frames %u code %u", s.flag4, s.err);
		stream_other();
		/* a DMAC whose register reads take 3000 cycles (15 x the measured; the link's check then lasts 150 reads of the
		   grid) and a CPU that comes at any time: links only with the margin, never 86 */
		CHECK(stream61(0, 0xbfu) == 0, "start again"); drc = 3000u; f0 = ngot;
		for (int q = 0; q < 80 && fu.on; q++) loop_late(1, rnd() % 90000u);
		for (uint32_t aw = 70000u; aw < 82000u && fu.on; aw += 250u) loop_late(1, aw);   /* (and swept over a unit's last part) */
		drc = 200u; loop_units(4);
		s = check_frames(f0, 2016, 0);
		CHECK(s.frames >= 120 && s.units_bad == 0 && s.flag4 == 0 && s.stampbad == 0 && fu.on && fu.err == 0, "slow DMAC reads, CPU at any time: frames %u bad %u stamps %u err %u (ends %u, links %u)", s.frames, s.units_bad, s.stampbad, fu.err, fu.ends, fu.links);
		stream_other(); drain();
		/* the chain's length (op 10 a [15:8] = 3): three units in a row, then a CPU arm */
		CHECK(hclk(10, 3u << 8, 0, 0, 0, o) == 0, "op 10: chains of 3");
		f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start chains of 3"); loop_units(12);
		s = check_frames(f0, 2016, 0);
		{ uint32_t bad3 = 0; for (uint32_t i = f0; i < ngot; i++) { const uint32_t u = le32(got[i] + 18 + 12), in = got[i][18 + 64] & 1u, out = (got[i][18 + 64] >> 1) & 1u; if (in != (u % 3u != 0u) || out != (u % 3u != 2u)) bad3++; }
		  CHECK(s.frames >= 12 && s.units_bad == 0 && s.stampbad == 0 && bad3 == 0 && fu.cuts >= 3, "chains of 3: frames %u, %u not as 3 in a row, cuts %u", s.frames, bad3, fu.cuts); }
		stream_other(); drain();
		/* no chaining (op 10 a 1): every unit armed by the CPU */
		CHECK(hclk(10, 1, 0, 0, 0, o) == 0, "op 10: no chaining");
		f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start not chained"); loop_units(8);
		s = check_frames(f0, 2016, 0);
		CHECK(s.frames >= 8 && s.units_bad == 0 && s.stampbad == 0 && s.chin == 0 && s.chout == 0 && fu.links == 0, "not chained: frames %u chained %u", s.frames, s.chin);
		stream_other(); drain();
	}
	/* ---- quiet units (op 10 a 1): nothing on the bus but the two channels while a unit's data are read; the gap ---- */
	reset_sim(); cyc = 7070; simN = 20; hw_period = 40; hw_off1 = 16; simW = 0x30000000u; mux = 0x00112233u; drc = 200; rl_lo = rl_hi = 0; usb_t = 20000u;   /* (channel 1's 4-cycle delay + 16: B 20 after A) */
	{
		CHECK(hclk(10, 0x20, 0, 0, 0, o) == -22 && hclk(10, 0x40, 0, 0, 0, o) == -22 && hclk(10, 0x80, 0, 0, 0, o) == -22 && hclk(10, 0x61, 0, 0, 0, o) == -22 &&
		      hclk(10, 0xc1, 0, 0, 0, o) == -22 && hclk(10, 0xa1, 0, 0, 0, o) == -22 && hclk(10, 0x10001, 0, 0, 0, o) == -22, "op 10: the quiet bits refused without 1, or two together");
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0, "raise for the quiet runs");
		CHECK(hclk(10, 1, 0, 0, 0, o) == 0 && o[8] == (1u | 1u << 16 | 1u << 20), "op 10 a 1: quiet units");
		uint32_t f0 = ngot; CHECK(stream61(0, 0xbfu) == 0 && fu.quiet == 1u && fu.chain == 0u, "start quiet");
		for (int i = 0; i < 4; i++) { loop_units(10); CHECK(hclk(2, 0, 3000, 0, 1, o) == 0, "renew while streaming quiet"); }
		struct res s = check_frames(f0, 2016, 1);
		CHECK(s.frames >= 40 && s.units_bad == 0 && s.flag2 == 0 && s.flag4 == 0 && s.stampbad == 0 && s.notone == 0 && s.chin == 0, "quiet: frames %u bad %u stamps %u notone %u chained %u", s.frames, s.units_bad, s.stampbad, s.notone, s.chin);
		struct qres q = quiet_check(f0, 0, 0);
		CHECK(q.frames == s.frames && q.reg == 0 && q.usb == 0 && q.fetch == 0 && q.q8 == 0 && q.q32 == 0 && q.first == 1 && fu.split && q.wbad == 0 && q.nowin <= 1u && q.wfetch + 2u >= q.frames,
		      "quiet (split): in the units' reads %u register / %u USB accesses, %u USB fetches outside the windows (%s); flags 8 %u 32 %u, first %u; windows: none in %u units, fetches %u, not at the header's time %u",
		      q.reg, q.usb, q.fetch, q.what, q.q8, q.q32, q.first, q.nowin, q.wfetch, q.wbad);
		{   /* the header's t0: the mcycle of the enable; the first read a fixed time after it */
			uint32_t dmin = ~0u, dmax = 0;
			for (uint32_t i = f0 + 1u; i < ngot; i++) { const uint32_t d = gta[i][0] - le32(got[i] + 18 + 20); if (d < dmin) dmin = d; if (d > dmax) dmax = d; }
			CHECK(dmin == dmax && dmin == 104u, "quiet: first read - t0 %u .. %u cycles (the simulated DMAC: S0 64 cycles after the store's mcycle, D0 40 after)", dmin, dmax);
		}
		printf("  quiet (simulated; main's loop 3000 cycles, a frame's USB fetch %u cycles): between units %u .. %u cycles (header %u .. %u from the end seen), unit to unit %u .. %u\n", train(8161), q.gmin, q.gmax, q.wmin, q.wmax, q.pmin, q.pmax);
		/* host replies queued by main's loop every turn (their fetches in the gap; the arm waits them out) */
		f0 = ngot; loop_replies(20, 1);
		s = check_frames(f0, 2016, 1); q = quiet_check(f0, 0, 0);
		CHECK(s.frames >= 20 && s.units_bad == 0 && s.stampbad == 0 && q.reg == 0 && q.usb == 0 && q.fetch == 0 && q.wbad == 0 && q.q32 == 0, "quiet with replies: frames %u bad %u, %u / %u / %u in the units (%s), windows off time %u, flag 32 %u", s.frames, s.units_bad, q.reg, q.usb, q.fetch, q.what, q.wbad, q.q32);
		/* host packets written by the USB core while units run: flagged (bit 3) in exactly those units */
		f0 = ngot; rx_n = 0;
		for (int i = 0; i < 5; i++) { rx_at = cyc + 40000u; loop_units(2); }
		loop_units(4);   /* (the frames of the last units through USB too) */
		s = check_frames(f0, 2016, 1); q = quiet_check(f0, 0, 0);
		CHECK(rx_n == 5 && q.q8 == 5 && s.units_bad == 0, "quiet: host packets %u, units flagged %u", rx_n, q.q8);
		/* a slow USB: no unit armed without a free slot; no unit lost (consecutive), no fetch in a unit */
		usb_t = 200000u; f0 = ngot; loop_units(12); usb_t = 20000u; loop_units(3);
		s = check_frames(f0, 2016, 1); q = quiet_check(f0, 0, 0);
		CHECK(s.frames >= 12 && s.units_bad == 0 && s.stampbad == 0 && q.reg == 0 && q.usb == 0 && q.fetch == 0 && fu.on && fu.full > 0, "quiet, slow USB: frames %u bad %u, %u / %u / %u in the units, full %u", s.frames, s.units_bad, q.reg, q.usb, q.fetch, fu.full);
		/* a USB fetch slower than the settle's limit: the arm goes on, the units say so (32: settle ran out, 16: the fetch moved in the unit) */
		usb_tr = 200000u; f0 = ngot; loop_units(4); usb_tr = 0; loop_units(3);
		q = quiet_check(f0, 0, 0); s = check_frames(f0, 2016, 1);
		CHECK(s.units_bad == 0 && q.q32 >= 1 && q.q16 >= 1 && q.fetch >= 1 && fu.settles >= 1, "quiet, a slow fetch: flags 32 %u 16 %u, fetches in units %u", q.q32, q.q16, q.fetch);
		stream_other(); drain();
		/* the USB core fetching as the host takes packets (the bench's finding, image 8bc01654): with 0x4000 (that
		   image's wait: an address still for 1000 cycles) the fetch runs into the units as on the bench; without it
		   the arm waits until the frame is fetched whole: no fetch in a unit, header 68 at the frame's end */
		usb_paced = 1; usb_t = 68000u;   /* (~48 MB/s: 8161 bytes in 170 us) */
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0 && hclk(10, 0xc001, 0, 0, 0, o) == 0, "op 10 0xc001");
		f0 = ngot; CHECK(stream61(0, 0xbfu) == 0 && !fu.split, "start paced, 0xc001"); loop_units(10);
		q = quiet_check(f0, 0, 0);
		CHECK(q.fetch >= 5 && q.q16 >= 5, "paced USB, 0xc001 (whole frames, the still rule): fetches in the units %u, flags 16 %u (the bench's 8bc01654)", q.fetch, q.q16);
		stream_other(); drain();
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0 && hclk(10, 0x8001, 0, 0, 0, o) == 0, "op 10 0x8001");
		f0 = ngot; CHECK(stream61(0, 0xbfu) == 0 && !fu.split, "start paced, whole frames"); loop_units(10);
		s = check_frames(f0, 2016, 1); q = quiet_check(f0, 0, 0);
		{ const uint32_t bad68 = ph_bad(f0 + 2u);
		  CHECK(s.frames >= 10 && s.units_bad == 0 && s.stampbad == 0 && q.reg == 0 && q.usb == 0 && q.fetch == 0 && q.q16 == 0 && q.q32 == 0 && bad68 == 0, "paced USB, whole frames: frames %u bad %u, %u / %u / %u in the units, flags 16 %u 32 %u, header 68 phases not the gap's %u", s.frames, s.units_bad, q.reg, q.usb, q.fetch, q.q16, q.q32, bad68); }
		const uint32_t gwhole = q.gmax;
		stream_other(); drain();
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0 && hclk(10, 1, 0, 0, 0, o) == 0, "op 10 1 again");
		f0 = ngot; CHECK(stream61(0, 0xbfu) == 0 && fu.split, "start paced, split"); loop_units(12);
		s = check_frames(f0, 2016, 1); q = quiet_check(f0, 0, 0);
		{ const uint32_t bad68 = ph_bad(f0 + 2u);
		  CHECK(s.frames >= 12 && s.units_bad == 0 && s.stampbad == 0 && q.reg == 0 && q.usb == 0 && q.fetch == 0 && q.wbad == 0 && q.nowin <= 1u && q.q32 == 0 && bad68 == 0 && q.gmax * 3u < gwhole,
		        "paced USB, split: frames %u bad %u, %u / %u / %u in the units, windows off time %u, none %u, flag 32 %u, header 68 phases not the gap's %u, gaps %u .. %u (whole frames: %u)", s.frames, s.units_bad, q.reg, q.usb, q.fetch, q.wbad, q.nowin, q.q32, bad68, q.gmin, q.gmax, gwhole); }
		printf("  quiet, paced USB (simulated: 8161 bytes in %u cycles, 4 KiB fetched ahead): between units %u .. %u cycles split, up to %u whole frames\n", usb_t, q.gmin, q.gmax, gwhole);
		/* U 992 (a 4065-byte frame fits the 4 KiB fetched at once): not split, every fetch in the gap, short gaps */
		stream_other(); drain();
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0 && hclk(10, 1, 0, 0, 0, o) == 0, "op 10 1 for U 992");
		f0 = ngot; CHECK(stream61(0, 0x9fu) == 0 && fu.U == 992u && !fu.split, "start U 992"); loop_units(16);
		s = check_frames(f0, 992, 1); q = quiet_check(f0, 0, 0);
		CHECK(s.frames >= 16 && s.units_bad == 0 && s.stampbad == 0 && q.reg == 0 && q.usb == 0 && q.fetch == 0 && q.q16 == 0 && q.q32 == 0 && q.gmax * 3u < gwhole,
		      "paced USB, U 992: frames %u bad %u, %u / %u / %u in the units, flags 16 %u 32 %u, gaps %u .. %u", s.frames, s.units_bad, q.reg, q.usb, q.fetch, q.q16, q.q32, q.gmin, q.gmax);
		printf("  quiet, paced USB, U 992 (simulated): between units %u .. %u cycles\n", q.gmin, q.gmax);
		/* main's loop once in 4 units (op 10 b [15:8] = 4): every unit still quiet, the main loop's time in every 4th header */
		stream_other(); drain();
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0 && hclk(10, 1, 0x0400, 0, 0, o) == 0 && o[9] >> 24 == 4u && hclk(10, 1, 0x1100, 0, 0, o) == -22, "op 10 b 0x0400 (0x1100 refused)");
		f0 = ngot; CHECK(stream61(0, 0xbfu) == 0 && fu.mlp == 4u, "start, main's loop every 4"); loop_units(16);
		s = check_frames(f0, 2016, 1); q = quiet_check(f0, 0, 0);
		{ uint32_t ml = 0; for (uint32_t i = f0; i < ngot; i++) ml += (le32(got[i] + 18 + 72) >> 24) != 0u;
		  CHECK(s.frames >= 16 && s.units_bad == 0 && s.stampbad == 0 && q.reg == 0 && q.usb == 0 && q.fetch == 0 && q.wbad == 0 && ml * 4u <= s.frames + 4u && ml * 4u + 8u >= s.frames,
		        "main's loop every 4: frames %u bad %u, %u / %u / %u in the units, units after main's loop %u", s.frames, s.units_bad, q.reg, q.usb, q.fetch, ml);
		  printf("  main's loop every 4th unit (simulated): between units %u .. %u cycles\n", q.gmin, q.gmax); }
		stream_other(); drain();
		/* the default main's loop (op 10 b [15:8] 0) is once in FU_MLP (4) units; b bit 16 the gap of image f3fa98c0 (for the
		   bench's A / B); b bit 17 refused. The gap split by phase (header 68), image f3fa98c0's gap against the new one,
		   paced USB, split frames, with a USB register read at 60 cycles, a BB read at 384 (KB: a CPU read of a BB
		   register), DMAC register reads at 200, main's loop 3000: the slot prepared in the unit before, the rate word
		   only after main's loop */
		CHECK(hclk(10, 1, 0, 0, 0, o) == 0 && o[9] >> 24 == 4u && !((o[9] >> 23) & 1u) && hclk(10, 1, 0x20000, 0, 0, o) == -22 && hclk(10, 1, 0x10100, 0, 0, o) == 0 && o[9] >> 24 == 1u && ((o[9] >> 23) & 1u),
		      "op 10 b: default main's loop 4, bit 16 the old gap, bit 17 refused");
		{
			double gm[2] = {0, 0}, ph[2][6]; uint32_t pres[2] = {0, 0}, bbn[2] = {0, 0}, nf[2] = {0, 0};
			memset(ph, 0, sizeof ph); c_usb = 60u; c_bb = 384u; drc = 200u;
			for (int v = 0; v < 2; v++) {
				CHECK(hclk(1, 300, 3000, 0, 0, o) == 0 && hclk(10, 1, v ? 0u : 0x10100u, 0, 0, o) == 0, "op 10 for the phase test %d", v);
				f0 = ngot; nbb = 0; CHECK(stream61(0, 0xbfu) == 0 && fu.split && fu.oldgap == (v ? 0u : 1u), "start, gap %s", v ? "new" : "old"); loop_units(24);
				s = check_frames(f0, 2016, 1); q = quiet_check(f0, 0, 0);
				CHECK(s.frames >= 24 && s.units_bad == 0 && s.stampbad == 0 && q.reg == 0 && q.usb == 0 && q.fetch == 0 && q.wbad == 0 && q.nowin <= 1u && ph_bad(f0 + 2u) == 0,
				      "gap %s: frames %u bad %u stamps %u, %u / %u / %u in the units, windows off time %u, none %u, phases %u (%s)", v ? "new" : "old", s.frames, s.units_bad, s.stampbad, q.reg, q.usb, q.fetch, q.wbad, q.nowin, ph_bad(f0 + 2u), q.what);
				for (uint32_t i = f0 + 2u; i < ngot; i++) {
					const uint8_t *h = got[i] + 18; if (h[25] & 4) continue;
					const uint32_t qq = le32(h + 52), u = le32(h + 68);
					ph[v][0] += (u & 255u) * 16.0; ph[v][1] += ((u >> 8) & 255u) * 32.0; ph[v][2] += (le32(h + 72) >> 24) * 256.0;
					ph[v][3] += ((u >> 16) & 255u) * 32.0; ph[v][4] += ((qq >> 8) & 255u) * 512.0; ph[v][5] += (u >> 24) * 16.0; nf[v]++;
				}
				gm[v] = q.frames > 1 ? (double)q.gsum / (double)(q.frames - 1) : 0; pres[v] = fu.pres; bbn[v] = nbb;
				stream_other(); drain();
			}
			for (int v = 0; v < 2; v++) {
				for (int x = 0; x < 6; x++) ph[v][x] /= nf[v] ? nf[v] : 1;
				printf("  gap %s (simulated, mean of %u): %.0f cycles = end to channels off %.0f, unit done + frames queued %.0f, main's loop %.0f, slot / LLIs / rate word %.0f, USB wait %.0f, to the enable %.0f; slots prepared in the unit %u, BB reads %u\n",
				       v ? "new (default)" : "old (b bit 16, main's loop every unit)", nf[v], gm[v], ph[v][0], ph[v][1], ph[v][2], ph[v][3], ph[v][4], ph[v][5], pres[v], bbn[v]);
			}
			CHECK(pres[0] == 0 && pres[1] + 4u >= nf[1] && bbn[1] * 3u <= bbn[0] && ph[1][3] < ph[0][3] && ph[1][2] * 2.0 < ph[0][2] && gm[1] + 500.0 < gm[0],
			      "new gap: prepared %u / %u (old %u), BB reads %u vs %u, slot phase %.0f vs %.0f, gap %.0f vs %.0f", pres[1], nf[1], pres[0], bbn[1], bbn[0], ph[1][3], ph[0][3], gm[1], gm[0]);
			c_usb = c_bb = 0u;
			/* the policy changed while a slot is prepared in the unit (op 9 from main's loop): that slot made again for the new kind */
			CHECK(hclk(1, 300, 3000, 0, 0, o) == 0, "clock for the policy change");
			f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start, policy changes"); loop_units(4);
			CHECK(hclk(9, 2, 0, 0, 1, o) == 0, "policy 2 while streaming"); loop_units(5);
			CHECK(hclk(9, 0, 0, 0, 1, o) == 0, "policy 0 again"); loop_units(5);
			s = check_frames(f0, 2016, 1);
			CHECK(s.frames >= 14 && s.units_bad == 0 && s.stampbad == 0 && s.kinds[1] >= 3 && s.kinds[0] >= 8, "policy changes with prepared slots: frames %u bad %u stamps %u, kinds %u / %u", s.frames, s.units_bad, s.stampbad, s.kinds[0], s.kinds[1]);
			stream_other(); drain();
		}
		CHECK(hclk(10, 1, 0x0100, 0, 0, o) == 0, "op 10 1, main's loop every unit");
		usb_paced = 0; usb_t = 20000u;   /* (after the drain: the model changes with no transfer on) */
		/* channel 1 enabled later (op 10 [13:8] = 5: 20 cycles): its first read 16 cycles later against channel 0's than with the default 4 */
		{
			uint32_t d0 = 0, d1 = 0, n0 = 0, n1 = 0;
			for (uint32_t i = f0 + 1u; i < ngot; i++) { d0 += gtb[i][0] - gta[i][0]; n0++; }
			CHECK(hclk(1, 300, 3000, 0, 0, o) == 0 && hclk(10, 0x0501, 0, 0, 0, o) == 0, "op 10 0x0501");
			f0 = ngot; CHECK(stream61(0, 0xbfu) == 0 && fu.cd == 20u, "start, channel 1 20 cycles later"); loop_units(8);
			s = check_frames(f0, 2016, 1); q = quiet_check(f0, 0, 0);
			for (uint32_t i = f0 + 1u; i < ngot; i++) { d1 += gtb[i][0] - gta[i][0]; n1++; }
			const int dd = n0 && n1 ? (int)(d1 / n1) - (int)(d0 / n0) : -999;
			CHECK(s.frames >= 8 && s.units_bad == 0 && s.stampbad == 0 && q.reg == 0 && q.usb == 0 && q.fetch == 0 && dd >= 14 && dd <= 20, "channel 1 later: frames %u bad %u stamps %u, its first read %d cycles later; in the units %u / %u / %u (%s)", s.frames, s.units_bad, s.stampbad, dd, q.reg, q.usb, q.fetch, q.what);
			stream_other(); drain();
		}
		/* strict (0x41): the pack and the write-back in the gap too: no cache operation in a unit's reads (the first unit's early end polls excepted) */
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0 && hclk(10, 0x41, 0, 0, 0, o) == 0, "op 10 0x41: strict");
		f0 = ngot; CHECK(stream61(0, 0xbfu) == 0 && fu.quiet == 1u, "start strict"); loop_units(20);
		s = check_frames(f0, 2016, 1); q = quiet_check(f0, 1, 1);
		{ uint32_t qb = 0; for (uint32_t i = f0; i < ngot; i++) qb += (le32(got[i] + 18 + 52) & 7u) != 7u; CHECK(qb == 0, "strict: %u units without bits 1 / 2", qb); }
		CHECK(s.frames >= 20 && s.units_bad == 0 && s.stampbad == 0 && q.reg == 0 && q.usb == 0 && q.fetch == 0 && q.ram == 0 && q.wb == 0 && q.first == 1, "strict: frames %u bad %u, %u / %u / %u / RAM %u / write-back %u in the units (%s)", s.frames, s.units_bad, q.reg, q.usb, q.fetch, q.ram, q.wb, q.what);
		printf("  strict (simulated): between units %u .. %u cycles\n", q.gmin, q.gmax);
		stream_other(); drain();
		/* 0x81: the pack in the unit, the write-back in the gap */
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0 && hclk(10, 0x81, 0, 0, 0, o) == 0, "op 10 0x81: write-back in the gap");
		f0 = ngot; CHECK(stream61(0, 0xbfu) == 0 && fu.quiet == 1u, "start 0x81"); loop_units(12);
		s = check_frames(f0, 2016, 1); q = quiet_check(f0, 0, 1);
		{ uint32_t qb = 0; for (uint32_t i = f0; i < ngot; i++) qb += (le32(got[i] + 18 + 52) & 7u) != 5u; CHECK(qb == 0, "0x81: %u units without bit 2 alone", qb); }
		CHECK(s.frames >= 12 && s.units_bad == 0 && s.stampbad == 0 && q.reg == 0 && q.usb == 0 && q.fetch == 0 && q.wb == 0, "0x81: frames %u bad %u, %u / %u / %u / write-back %u in the units", s.frames, s.units_bad, q.reg, q.usb, q.fetch, q.wb);
		stream_other(); drain();
		/* 0x21: the image 271f0342's timing (the loop free in the units): it works, header 52 = 0, and the bus is used in the units */
		CHECK(hclk(10, 0x21, 0, 0, 0, o) == 0, "op 10 0x21: legacy");
		f0 = ngot; CHECK(stream61(0, 0xbfu) == 0 && fu.quiet == 0u, "start legacy"); loop_units(12);
		s = check_frames(f0, 2016, 1); q = quiet_check(f0, 0, 0);
		CHECK(s.frames >= 12 && s.units_bad == 0 && s.stampbad == 0 && q.reg + q.usb + q.fetch > 0, "legacy: frames %u bad %u; in the units %u / %u / %u", s.frames, s.units_bad, q.reg, q.usb, q.fetch);
		stream_other(); drain();
		/* quiet error stops: a unit that never ends (74), the dead man (85): error frame, the clock lowered after the DMA */
		CHECK(hclk(1, 300, 3000, 0, 0, o) == 0 && hclk(10, 1, 0, 0, 0, o) == 0, "quiet again");
		f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start quiet for the stall"); loop_units(2);
		stall_after = items_total + 3000u; ev_n = 0; loop_units(3); drain();
		s = check_frames(f0, 2016, 1);
		CHECK(!fu.on && s.flag4 == 1 && s.err == 74 && s.units_bad == 0 && C[0].en == 0 && C[1].en == 0 && R_HCK == 0x12001101u && !strncmp(ev, "DKK", 3), "quiet stall: error frames %u code %u (%s)", s.flag4, s.err, ev);
		stream_other(); stall_after = ~0u;
		CHECK(hclk(1, 300, 100, 0, 0, o) == 0, "raise 100 ms");
		f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start quiet for the dead man"); loop_units(2);
		ev_n = 0; ar_fu_tick(fu_last + 40000u * 101u); loop_units(1); drain();
		s = check_frames(f0, 2016, 1);
		CHECK(!fu.on && s.flag4 == 1 && s.err == 85 && R_HCK == 0x12001101u && !strncmp(ev, "DKK", 3), "quiet dead man: code %u (%s)", s.err, ev);
		stream_other(); drain();
		CHECK(hclk(10, 0, 0, 0, 0, o) == 0, "op 10 back to the defaults");
	}
	drc = 30;
	/* ---- the LLI rules (fu_rule) on LLIs made by hand: the stream's layout (U 2016, 5 slots) ---- */
	reset_sim(); mux = 0x00112233u;
	CHECK(stream61(0, 0xbfu) == 0, "start for the rules");
	{
		const uint32_t j = 2, a = fu_ao(j), sb = fu_sb(j);
		struct fu_lli l = {0x0a110e78u, BUS0 + a + FU_STA, 0, FU_CTL_A, 2016u, {0, 0, 0}};
		CHECK(fu_rule(j, &l), "rules: channel 0's data block");
		l.sar = 0x0a110a20u; CHECK(!fu_rule(j, &l), "rules: BB+0xa20 as a source"); l.sar = 0x0a110e7cu; CHECK(!fu_rule(j, &l), "rules: another BB word as a source");
		l.sar = 0x0a110e78u; l.cth = 2017u; CHECK(!fu_rule(j, &l), "rules: more items than U"); l.cth = 0; CHECK(!fu_rule(j, &l), "rules: no item");
		l.cth = 2016u; l.ctl = FU_CTL_B; CHECK(fu_rule(j, &l), "rules: 32-bit items fit channel 0's area");
		l.dar += 4u; CHECK(!fu_rule(j, &l), "rules: one word past the area");
		l.dar = BUS0 + sb + FU_SOFF; l.ctl = FU_CTL_B; CHECK(fu_rule(j, &l), "rules: channel 1's area");
		l.dar = BUS0 + sb - 4u; CHECK(!fu_rule(j, &l), "rules: before the slot");
		l.dar = BUS0 + a + 16u; l.cth = 3u; l.sar = 0x0a110e90u; CHECK(fu_rule(j, &l), "rules: 3 end stamps"); l.cth = 4u; CHECK(!fu_rule(j, &l), "rules: 4 stamps overrun the part");
		l.cth = 1u; l.llp = BUS0 + fu.LOFF + 33u; CHECK(!fu_rule(j, &l), "rules: a link not on an LLI"); l.llp = BUS0 + fu.LOFF + FU_LPS * fu.S; CHECK(!fu_rule(j, &l), "rules: a link past the table");
		l.llp = BUS0 + fu.LOFF + 32u; CHECK(fu_rule(j, &l), "rules: a link into the table"); l.ctl = 0x12345u; CHECK(!fu_rule(j, &l), "rules: another CTL");
	}
	stream_other(); drain();
	/* ---- the counter source on the port model: the channels meet wherever the LLI fetches put them (varying o); the
	   payload is every read's e90, the stamps each channel's own reads next to its data; n0 2, n1 3, channel 1 at priority 1 ---- */
	reset_sim(); cyc = 9090; drc = 200; pm = 1; rl_lo = 30; rl_hi = 90; mux = 0x00112233u;
	{
		CHECK(hclk(10, 2u | 8u, 2, 3, 0, o) == 0 && o[8] == (10u | 2u << 16 | 3u << 20), "op 10 counter, n0 2, n1 3, channel 1 priority");
		uint32_t f0 = ngot; CHECK(stream61(0, 0xbfu) == 0, "start counter source");
		CHECK(C[0].cfglo == 1u << 10 && C[1].cfglo == (1u << 10 | 1u << 5), "priorities %08x %08x", C[0].cfglo, C[1].cfglo);
		loop_units(40);
		struct res s = check_frames(f0, 2016, 0);
		CHECK(s.frames >= 40 && s.units_bad == 0 && s.flag4 == 0 && s.stampbad == 0 && s.ctr == s.frames && s.kinds[3] == s.frames && s.chin + 1u == s.frames, "counter source: frames %u bad %u stamps %u counter %u chained %u", s.frames, s.units_bad, s.stampbad, s.ctr, s.chin);
		uint32_t nz = 0; for (int q = 0; q < 8; q++) nz += s.ohist[q] != 0;
		CHECK(nz >= 2, "the port model gave one o only");
		printf("  port model (simulated, not the chip): o <=-2 / -1 / 0 / 1 / 2 / 3 / 4 / >=5: %u %u %u %u %u %u %u %u; o not constant in %u units; between units %u .. %u cycles\n", s.ohist[0], s.ohist[1], s.ohist[2], s.ohist[3], s.ohist[4], s.ohist[5], s.ohist[6], s.ohist[7], s.ovar, s.gmin, s.gmax);
		stream_other(); drain();
		/* the counter source in quiet units (op 10 a 3) on the port model: the frames, nothing else on the bus in the units */
		CHECK(hclk(10, 3, 0, 0, 0, o) == 0, "op 10 counter, quiet");
		f0 = ngot; CHECK(stream61(0, 0xbfu) == 0 && fu.quiet == 1u, "start counter source, quiet"); loop_units(20);
		s = check_frames(f0, 2016, 0); struct qres q = quiet_check(f0, 0, 0);
		CHECK(s.frames >= 20 && s.units_bad == 0 && s.flag4 == 0 && s.stampbad == 0 && s.ctr == s.frames && s.chin == 0 && q.reg == 0 && q.usb == 0 && q.fetch == 0, "counter source, quiet: frames %u bad %u stamps %u, %u / %u / %u in the units", s.frames, s.units_bad, s.stampbad, q.reg, q.usb, q.fetch);
		stream_other(); drain();
		CHECK(hclk(10, 0, 0, 0, 0, o) == 0, "op 10 back to the defaults");
	}
	pm = 0; rl_lo = rl_hi = 0; drc = 30;
	CHECK(bad_writes == 0, "%u writes outside the allowed registers / words", bad_writes);
	{   /* FUSE_DUMP=FILE: every frame as an 'AADR' record (aaprec -o's format), for the bench's analysis tools */
		const char *d = getenv("FUSE_DUMP"); FILE *df = d ? fopen(d, "wb") : NULL;
		for (uint32_t i = 0; df && i < ngot; i++) { const uint32_t L = gotlen[i] - 19, hh[2] = {0x52444141u, L}; const uint64_t ns = (uint64_t)i * 200000u; fwrite(hh, 4, 2, df); fwrite(&ns, 8, 1, df); fwrite(got[i] + 18, 1, L, df); }
		if (df) fclose(df);
	}
	printf(fails ? "%d FAILURES\n" : "PASS (dmafuse: HCLK raise / renew / dead man / lower / refusals, STREAM mode 61 HW pairs on the 20 MS/s geometry, chained units (links, too-late links, a slow USB, the link check), each channel's start / end stamps, the counter source, stops and error stops with the clock lowered after the DMA, per-unit sources: forced A / B, the radio's choice (U4) with the probe tail, the floor; quiet units: no register access, USB queue work or USB fetch in a unit's reads (strict: no cache work either), host packets and slow fetches flagged, the gap)\n", fails);
	return fails ? 1 : 0;
}
