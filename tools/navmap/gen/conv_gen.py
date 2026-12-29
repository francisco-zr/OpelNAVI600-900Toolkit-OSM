"""Run the firmware converter on every generated block (needs no reference: success + sane output size)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, pickle, collections
from conv import Converter
from rnwdec2 import all_blocks
GEN = sys.argv[1]; G = pickle.load(open(os.path.join(GEN, 'gen.pkl'), 'rb'))
todo = sorted(set(G['inset']) | set(map(tuple, G['mains'])))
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
