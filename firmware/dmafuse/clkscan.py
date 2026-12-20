"""Review of the dmafuse image's disassembly (objdump -d --no-show-raw-insn of its zephyr.elf), as the bandwidth lab's
tools/clkscan.py did for the lab images:
    python3 -I clkscan.py IMAGE.dis
1. Every store that can reach the clock block 0x0a104000..0x0a1040ff. Registers set from constants (lui / addi / li /
   mv) are followed through each function in text order; a sw / sh / sb whose base register holds a constant is
   checked. Allowed: ar_fu_ck_up and ar_fu_ck_down (this patch: exactly two stores each, to 0x0a104004, of the
   words 0x14001101 / 0x94001101 and 0x14001101 / 0x12001101) and Open8030's boot-time ar_rf_load_defaults (stock,
   in every image). Anything else fails.
2. Stores to the BB page 0x0a110000..0x0a111fff by the dmafuse functions (ar_fu_*, fu_*): must be none.
3. Stores to BB+0xa20 anywhere: only the stock configure_monitor (in every image) is allowed.
4. Calls made by the dmafuse functions: only to each other, the USB zero-copy functions, the cache helper and the
   compiler's memset / 64-bit division helpers.
Prints the findings and "CLKSCAN OK" or "CLKSCAN FAIL" (exit status 1)."""
import re
import sys

rx_fn = re.compile(r'^([0-9a-f]+) <([^>]+)>:')
rx_in = re.compile(r'^\s+([0-9a-f]+):\s+(\S+)\s*(.*)$')
fn = None
regs = {}
hist = []
clk = {}
bb = {}
a20 = {}
calls = {}


def val(x):
    try:
        return int(x, 0)
    except ValueError:
        return None


def ours(f):
    return f.startswith(('ar_fu_', 'fu_'))


for line in open(sys.argv[1]):
    m = rx_fn.match(line)
    if m:
        fn = m.group(2)
        regs = {}
        hist = []
        continue
    m = rx_in.match(line)
    if not m or fn is None:
        continue
    addr, op, args = m.groups()
    op = op[2:] if op.startswith('c.') else op
    a = [x.strip() for x in args.split('#')[0].split(',')]
    hist.append('%s %s %s' % (addr, op, args.split('#')[0].strip()))
    hist = hist[-7:]
    if op == 'lui' and len(a) == 2:
        v = val(a[1])
        regs[a[0]] = (v << 12) & 0xffffffff if v is not None else None
        continue
    if op == 'li' and len(a) == 2:
        v = val(a[1])
        regs[a[0]] = v & 0xffffffff if v is not None else None
        continue
    if op in ('addi', 'mv') and len(a) >= 2:
        src = a[1] if not (op == 'addi' and len(a) == 2) else a[0]
        imm = val(a[2]) if op == 'addi' and len(a) == 3 else val(a[1]) if op == 'addi' else 0
        if src in regs and regs[src] is not None and imm is not None:
            regs[a[0]] = (regs[src] + imm) & 0xffffffff
        else:
            regs[a[0]] = None
        continue
    if op in ('sw', 'sh', 'sb', 'swsp') and len(a) == 2:
        mm = re.match(r'(-?\d+)\((\w+)\)', a[1])
        if mm and mm.group(2) in regs and regs[mm.group(2)] is not None:
            ea = (regs[mm.group(2)] + int(mm.group(1))) & 0xffffffff
            sv = regs.get(a[0]) if a[0] != 'zero' else 0
            if 0x0a104000 <= ea < 0x0a104100:
                clk.setdefault(fn, []).append((ea, op, sv, list(hist)))
            if 0x0a110000 <= ea < 0x0a112000 and ours(fn):
                bb.setdefault(fn, []).append((ea, list(hist)))
            if ea == 0x0a110a20:
                a20.setdefault(fn, []).append((ea, list(hist)))
        continue
    if op in ('jal', 'call', 'tail', 'j') and ours(fn):
        mm = re.search(r'<([^>+]+)', args)
        if mm and mm.group(1) != fn:
            calls.setdefault(fn, set()).add(mm.group(1))
    if op == 'jalr' and ours(fn):   # (an indirect call; a plain jr is a switch's jump table inside the function)
        calls.setdefault(fn, set()).add('(indirect %s)' % args.strip())
    if len(a) >= 1 and a[0] in regs and op not in ('sw', 'sh', 'sb', 'beq', 'bne', 'blt', 'bge', 'bltu', 'bgeu', 'beqz', 'bnez', 'j', 'jal', 'jr', 'ret', 'call', 'tail'):
        regs[a[0]] = None

bad = 0
want = {'ar_fu_ck_up': [0x14001101, 0x94001101], 'ar_fu_ck_down': [0x14001101, 0x12001101]}
for f, st in sorted(clk.items()):
    if f in want:
        ok = [s[0] for s in st] == [0x0a104004] * 2 and [s[1] for s in st] == ['sw', 'sw'] and [s[2] for s in st] == want[f]
        tag = 'dmafuse, as meant' if ok else 'dmafuse, NOT as meant'
        bad += not ok
    elif f == 'ar_rf_load_defaults':
        tag = 'stock boot (in every image)'
    else:
        tag = 'NOT ALLOWED'
        bad += 1
    print('== %s: %d store(s) to the clock block [%s]' % (f, len(st), tag))
    for ea, op, sv, h in st:
        print('   -> %s 0x%08x <- %s' % (op, ea, '0x%08x' % sv if sv is not None else '(not a constant)'))
        for x in h:
            print('      ' + x)
for f in want:
    if f not in clk:
        print('== %s: no clock store found' % f)
        bad += 1
print('== dmafuse functions storing to the BB page: %s' % (', '.join(sorted(bb)) if bb else 'none'))
bad += len(bb)
print('== stores to BB+0xa20: %s' % (', '.join(sorted(a20)) if a20 else 'none'))
bad += len([f for f in a20 if f != 'configure_monitor'])
okc = ('ar_usb_tx_room', 'ar_usb_tx_poll', 'ar_usb_zc_busy', 'ar_usb_tx_cur', 'ar_usb_send_zc', 'ar_usb_zc_mark_cleaned', 'ar_aa_dms_dc',
       'memset', '__udivdi3', '__umoddi3')   # (the compiler's own helpers: zeroing, 64-bit division)
for f, cs in sorted(calls.items()):
    other = sorted(c for c in cs if not ours(c) and c not in okc)
    print('== %s calls %s%s' % (f, ', '.join(sorted(cs)), ('   NOT ALLOWED: ' + ', '.join(other)) if other else ''))
    bad += len(other)
print('CLKSCAN OK' if not bad else 'CLKSCAN FAIL (%d)' % bad)
sys.exit(1 if bad else 0)
