"""The committed firmware/open8030-analog-dmafuse.patch carries this directory's fuse.inc unchanged (the host test,
make fusiontest, tests fuse.inc; the image is built from the patch): fuse.inc's lines must be the patch's added
lines, in one piece, and the dmadiv patch's added lines must all be in it too but the three mkfuse.py edits (the
STREAM validity line, the DMA mode list, main's gate line). Run mkfuse.sh after a change.
    python3 -I firmware/dmafuse/patchcheck.py"""
import os
import sys

here = os.path.dirname(os.path.abspath(__file__))
fw = os.path.dirname(here)
inc = open(os.path.join(here, 'fuse.inc'), encoding='utf-8').read().replace('\r', '').split('\n')
while inc and inc[-1] == '':
    inc.pop()
pat = [l[1:] for l in open(os.path.join(fw, 'open8030-analog-dmafuse.patch'), encoding='utf-8').read().replace('\r', '').split('\n')
       if l.startswith('+') and not l.startswith('+++')]
div = [l[1:] for l in open(os.path.join(fw, 'open8030-analog-dmadiv.patch'), encoding='utf-8').read().replace('\r', '').split('\n')
       if l.startswith('+') and not l.startswith('+++')]
ok = any(pat[i:i + len(inc)] == inc for i in range(len(pat) - len(inc) + 1))
missing = len(set(div) - set(pat))
print('patchcheck: fuse.inc %s in open8030-analog-dmafuse.patch; dmadiv lines missing from it: %d' % ('IS' if ok else 'is NOT', missing))
sys.exit(0 if ok and missing == 3 else 1)
