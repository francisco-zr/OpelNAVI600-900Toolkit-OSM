"""Run the firmware converter on every block of a generated set that differs from the card: the regenerated
blocks, the outer blocks renumbered around them and the level-2 blocks (needs no reference: success + output)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, pickle, collections
from conv import Converter
GEN = sys.argv[1]; G = pickle.load(open(os.path.join(GEN, 'gen.pkl'), 'rb'))
from rnwdec2 import D, blocks_of
mv = G.get('moves', {})
todo = {(f, mv.get((f, P), P)) for f, P in set(G['inset']) | set(map(tuple, G['mains']))}
for f in sorted(os.listdir(GEN)):
    if not f.endswith('.dat'): continue
    a = open(os.path.join(GEN, f), 'rb').read(); b = open(os.path.join(D, f), 'rb').read()
    for h in blocks_of(a):
        P = h['P']; w0 = struct.unpack_from('<H', a, P)[0]
        if a[P:P + w0] != b[P:P + w0]: todo.add((f, P))
todo = sorted(todo); print('blocks', len(todo), collections.Counter(f for f, P in todo))
c = Converter(); st = collections.Counter()
for f, P in todo:
    d = open(os.path.join(GEN, f), 'rb').read(); w0 = struct.unpack_from('<H', d, P)[0]
    blk = d[P:P + w0]
    try:
        out = c.convert(blk); st['ok'] += 1
        if not out: st['empty output'] += 1; print('empty', f, P)
    except Exception as x:
        st['error'] += 1; print('error', f, P, repr(x)[:150])
print(dict(st))
