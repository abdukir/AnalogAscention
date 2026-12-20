"""Turn an Open8030 tree with firmware/open8030-analog-dmadiv.patch applied into the dmafuse tree (STREAM mode 61, the
two-antenna pair stream, and the guarded bus clock: firmware/dmafuse/fuse.inc).
    python3 -I mkfuse.py TREE
Edits (each anchor must match exactly once):
  src/rf_device.c  ar_aa_dms hands ops 0 / 1 / 2 to ar_fu_dms first (mode 61); ar_aa_poke tells ar_fu_poked every
                   word it wrote, read back (the gain codes BB+0x014); fuse.inc appended at the end.
  src/main.c       STREAM accepts mode 61 (n up to 29 bits, as 51 .. 59); any STREAM request for another mode lowers a
                   raised clock first (ar_fu_stream_other); main's loop runs ar_fu_gate after ar_aa_zs_gate and the
                   dead man (ar_fu_tick, with the loop's own mtime read); request 0x0c5a004e (HCLK, ar_fu_hclk).
  src/usb_device.c ar_usb_tx_cur() appended: the bulk-IN transfer in flight (buffer, length), for mode 61's USB wait.
Then firmware/dmafuse/mkfuse.sh takes `git diff` of the tree as firmware/open8030-analog-dmafuse.patch."""
import os
import sys

tree = sys.argv[1]
here = os.path.dirname(os.path.abspath(__file__))


def rep(s, a, b, n=1):
    assert s.count(a) == n, (a[:90], s.count(a))
    return s.replace(a, b)


p = tree + '/src/rf_device.c'
s = open(p).read()
s = rep(s, "\tstruct aa_dms *const s = AA_DMS;\n\tif (op == 0) { return s->on ? AA_CALL(ar_aa_dms_stop)(0) : 0; }\n",
        "\tstruct aa_dms *const s = AA_DMS;\n"
        "\t{ extern int ar_fu_dms(uint32_t op, uint32_t a, uint32_t b, uint32_t c, int *hd); int hd = 0; const int r = ar_fu_dms(op, a, b, c, &hd); if (hd) { return r; } }   /* (dmafuse) STREAM mode 61 */\n"
        "\tif (op == 0) { return s->on ? AA_CALL(ar_aa_dms_stop)(0) : 0; }\n")
s = rep(s, '\tfor (unsigned i = 0; i < n; i++) { out[i] = read32(BB + w[3 * i]); }\n\t*count = n;\n',
        '\tfor (unsigned i = 0; i < n; i++) { out[i] = read32(BB + w[3 * i]); }\n'
        '\t{ extern void ar_fu_poked(uint32_t off, uint32_t v); for (unsigned i = 0; i < n; i++) { ar_fu_poked(w[3 * i], out[i]); } }   /* (dmafuse) the gain codes as written */\n'
        '\t*count = n;\n')
s = s.rstrip('\n') + '\n' + open(os.path.join(here, 'fuse.inc')).read().replace('\r', '')
open(p, 'w').write(s)

p = tree + '/src/main.c'
s = open(p).read()
s = rep(s, "\t\tuint32_t loop_started = *(volatile uint32_t *)0xe000bff8u;\n",
        "\t\tuint32_t loop_started = *(volatile uint32_t *)0xe000bff8u;\n"
        "\t\t{ extern volatile uint32_t aa_fu_armed; extern void ar_fu_tick(uint32_t now); if (aa_fu_armed) { ar_fu_tick(loop_started); } }   /* (dmafuse) the bus clock's dead man */\n")
s = rep(s, "\t\tif (aa_stream_on >= 29) { extern void ar_aa_zs_gate(void); ar_aa_zs_gate(); }",
        "\t\tif (aa_stream_on >= 29) { extern void ar_aa_zs_gate(void); ar_aa_zs_gate(); { extern void ar_fu_gate(void); ar_fu_gate(); } }   /* (dmafuse: mode 61's unit gate) */")
s = rep(s, "v[0] == 51 || v[0] == 53 || v[0] == 55 || v[0] == 57 || v[0] == 59 ? v[2] >> 29",
        "v[0] == 51 || v[0] == 53 || v[0] == 55 || v[0] == 57 || v[0] == 59 || v[0] == 61 ? v[2] >> 29")
s = rep(s, "v[0] == 51 || v[0] == 53 || v[0] == 55 || v[0] == 57 || v[0] == 59;\n",
        "v[0] == 51 || v[0] == 53 || v[0] == 55 || v[0] == 57 || v[0] == 59 || v[0] == 61;   /* (dmafuse: 61) */\n")
s = rep(s, "\t\tif (!status) {\n\t\t\textern int ar_aa_dms(uint32_t op, uint32_t a, uint32_t b, uint32_t c);\n",
        "\t\tif (!status) {\n"
        "\t\t\tif (v[0] != 61) { extern void ar_fu_stream_other(void); ar_fu_stream_other(); }   /* (dmafuse) nothing but mode 61 at the raised bus clock */\n"
        "\t\t\textern int ar_aa_dms(uint32_t op, uint32_t a, uint32_t b, uint32_t c);\n")
s = rep(s, '\t/* AscentAnalog PEEK (0x0c5a0040): u32 address, u32 count -> count raw 32-bit MMIO/memory words. */\n',
'''	/* AscentAnalog HCLK (0x0c5a004e; dmafuse): the bus clock for mode 61, rf_device.c ar_fu_hclk. */
	if (frame->reqid == UINT32_C(0x0c5a004e) && !frame->status && frame->length == 20) {
		extern int ar_fu_hclk(const uint32_t *w, uint32_t out[16], unsigned streaming);
		uint32_t mw[5], o[16];
		const uint8_t *p = frame->payload;
		for (unsigned k = 0; k < 5; k++) { mw[k] = p[4*k] | (uint32_t)p[4*k+1] << 8 | (uint32_t)p[4*k+2] << 16 | (uint32_t)p[4*k+3] << 24; }
		int status = ar_fu_hclk(mw, o, aa_stream_on != 0);
		for (unsigned i = 0; i < 16; i++) {
			for (unsigned byte = 0; byte < 4; byte++) { transformed[4 * i + byte] = o[i] >> (8 * byte); }
		}
		struct ar_frame response = {.reqid = frame->reqid, .msgid = frame->msgid, .status = status,
			.payload = transformed, .length = 64};
		size_t size = ar_encode(reply, sizeof reply, &response);
		(void)bus->send(reply, size); return;
	}
	/* AscentAnalog PEEK (0x0c5a0040): u32 address, u32 count -> count raw 32-bit MMIO/memory words. */
''')
open(p, 'w').write(s)

p = tree + '/src/usb_device.c'
s = open(p).read()
assert 'ar_usb_tx_cur' not in s and s.count('int ar_usb_send_zc(const uint8_t *data, size_t length)') == 1
s = s.rstrip('\n') + '''

/* AscentAnalog dmafuse: the bulk-IN transfer in flight (NULL when none): its buffer and length */
const uint8_t *ar_usb_tx_cur(size_t *length)
{
	if (!configured || !tx_pending || !tx_count) return NULL;
	*length = transmit_lengths[tx_head];
	return transmit_ext[tx_head] ? transmit_ext[tx_head] : transmit_buffers[tx_head];
}
'''
open(p, 'w').write(s)
print('mkfuse ok')
