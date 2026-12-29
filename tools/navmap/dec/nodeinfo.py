import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, math, collections, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rnwdec2 import D, all_blocks, nodes
C = math.cos(math.radians(40.8)); M = 111320
BB = (0.47, 40.77, 0.57, 40.85)
def node_records(d, h):
    P = h['P']; o4, n4 = h['secs'][4]; out = []
    for i in range(n4):
        a, b, n, off = struct.unpack_from('<BBHH', d, P + o4 + 6 * i)
        pairs = [struct.unpack_from('<HH', d, P + off + 4 * j) for j in range(n - 1)]
        out.append(dict(i=i, a=a, b=b, n=n, pairs=pairs))
    return out
def load():
    recs = []
    for f in ('nav29367.dat', 'nav29317.dat', 'nav29090.dat'):
        d, hs = all_blocks(f)
        for h in hs:
            if h['mask'] == 0x53f or 8 not in h['secs'] or 4 not in h['secs']: continue
            ns = nodes(d, h)
            if not any(BB[0] <= x <= BB[2] and BB[1] <= y <= BB[3] for x, y in ns): continue
            for r, p in zip(node_records(d, h), ns):
                r.update(f=f, P=h['P'], xy=p); recs.append(r)
    return recs
